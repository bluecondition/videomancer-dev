-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Affiche
-- Author:              czartroniks
--
-- The street wall where posters have been pasted over posters for years, all of them made of the live picture. On top is the picture as a
-- photograph; below it a black and white print in dots, slanted; below that a poster of big letters, darker where the picture is dark;
-- below that a print in four flat inks, taken further to the right in the picture; and at the bottom the brown board. Every sheet is torn by
-- itself: each has a smooth noise that does not move, and wherever that lies below the sheet's level the sheet is gone. An edge is ragged,
-- shows the white core of the paper, curls, and lays a shadow on the sheet below. P12 tears deeper, one sheet after the other.
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end); g_go = pixel 0 is at t3, g_avid = t4
--   p_in      input latch (U / V swapped here: inside, U is Cb and V is Cr), source, field start s_fld, counters
--   p_osc     the built-in picture for S11 = Osc: three smooth travelling waves, clipped into soft coloured lights
--   p_rlv     a ring in block RAM carries picture, avid and syncs to the last stages
--   p_cam     K6: the picture fades to the program's own (p_own: big discs and a slanting band that travel)
--   p_cell    the cell clock, and the two lines counted down the screen: one for the cells coming in, one for the map on its way out
--   p_cap     80 x 45 cells: 8 x 8 samples each
--   p_pas     two passes a row of cells: a smooth, levelled map of the whole frame's brightness, one field old, that lies exactly on the
--             live picture. A: two one-pole steps down, one across. B: one step back across, levels, how much the picture counts.
--             A cell follows only a change of two steps or more and stops one step short of it: camera noise does not move the tears
--   p_srv     counts the cells beyond a line, for the automatic levels
--   p_cpu     a tiny processor: levels, knobs, and once a field the steps of everything below: how fast the tears, the dots and the letters
--             are walked through at this raster and this knob, the sheets' levels, the inks' levels. Its program is in this file, in the
--             lines that start with "--|"; the table r_pm below them is made from those lines
--   p_red     the map worked out for the next line, a column at a time, straight between two rows
--   p_walk    the same along the line, straight between two columns
--   p_line    a field's and a line's beginnings: places in the tears, the dots and the letters. In a line it reads the four levels and the
--             two widths out of the processor's memory, eight words in turn; after a line the steps down
--   p_tear    the tears. Eight clocks go round: four sheets, a coarse and a finer look into one tile of noise each (the finer one pushed
--             sideways by the coarse one). For every sheet two loops that run straight between the eighth clocks: how far above its level
--             the noise is here (a_a), and the same a little further up and to the left (a_m: the shadow, the highest of the sheets above)
--   p_mov     what moves: a slow copy of the map on 40 x 23 points (S8). What moved is forgotten evenly, so a hole closes without steps
--   p_rag     the ragged edge: a small tile of fine noise, straight between its points; and the picture's tone (S7)
--   p_rmd     the map, late: at its pixel in the engine
--   p_half    the dots: how far the pixel is from the middle of its dot, against the map
--   p_type    the letters: sixteen, 16 x 16 points of four steps each, straight between the points
--   p_ink     the four inks' tone, and a line of them kept
--   p_pix     which sheet is seen, its white core, its colour, its light; and light x colour
--   p_rco     the colours of the five poster sets
--   p_wea     grain, the runs of weathered paper (S9), the scratches on the board
--   p_out     light to luma (white 767), [1 2 1] on Y, U and V, blanking gate, U / V swapped back
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it.
--
--   t4   s4_y, s4_oy       t5   s5_y; s_x = the pixel's number       t8   d_t the map, 8.4 bits (0 .. 4095)
--   C_F - 2  m_a the map again           C_F  a_a, a_m, r_r (the ragged edge and the tone), a_w (the white core), a_x (wrinkles)
--   C_F + 1  e_1 sheets above or below their levels        + 2  which one is seen      + 3  how far inside its edge, and the shadow
--   C_F + 4  c_ix its colour's number, d_p, d_s, d_c its light in 64ths of a halving        + 5, + 6  their sum d_f, c_w the colour
--   C_F + 6  (C_P) l_y, l_u, l_v the live picture: light is the 10-bit code (black 64, white 940), colour +-256; p_av(C_P) = it holds a pixel
--   C_F + 7  x_y the light, x_c Cb or Cr (taken in turn, for two pixels), f_l the factor       + 8  products      + 9  their sums
--   C_F + 10 (C_E) s_ey, s_eu, s_ev      C_E + 4 = data_out
--
-- The map: 80 x 45 cells, 24 pixels each at 1080 lines, 16 at 720, 9 at SD; 48 rows are kept (three below the picture, for the smoothing).
-- A row of cells is finished when the row below it has come in, and only then written: the lines being drawn never use a half-new map.
-- Everything on the wall is measured in pixels of 1080 lines, so it looks the same at every size.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture affiche of program_top is

    constant C_T   : natural := 8;             -- the stage of d_t
    constant C_F   : natural := 46;            -- the stage of a_a, the tears at this pixel
    constant C_P   : natural := C_F + 6;       -- the stage of l_y, l_u, l_v (the processor's table tm stands on it)
    constant C_E   : natural := C_F + 10;      -- the stage of s_ey, s_eu, s_ev
    constant C_LAT : natural := C_E + 4;       -- data_in -> data_out, must be a multiple of 4 (TOML: processing_delay_clks)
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
    type t_map  is array (0 to 4095) of std_logic_vector(C_PB - 1 downto 0);
    constant C_PMA : natural := 9;                                                       -- the processor's memory: 2 ** C_PMA words
    type t_pm   is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);

    signal r_lv  : t_r32  := (others => (others => '0'));   -- the live picture, avid and syncs
    signal r_ca  : t_r16  := (others => (others => '0'));   -- a cell row's running sums; the two states of the steps down (f_th)
    signal r_cb  : t_r16  := (others => (others => '0'));   -- the map on this line and the next, two banks of 80; the row between the passes (f_th)
    signal r_mp  : t_map  := (others => (others => '0'));   -- the map (f_ma)
    signal r_md  : t_r16  := (others => (others => '0'));   -- the map, waiting for its pixel
    type t_r2k is array (0 to 2047) of std_logic_vector(1 downto 0);
    signal r_ik  : t_r2k  := (others => (others => '0'));   -- a line of the inks' tones
    type t_r12 is array (0 to 1023) of std_logic_vector(11 downto 0);
    signal r_mv  : t_r12  := (others => (others => '0'));   -- movement: a slow copy of the map (8), what is left of the movement (4)

    -- the tables
    type t_r8  is array (0 to 511)  of std_logic_vector(7 downto 0);
    type t_r4  is array (0 to 1023) of std_logic_vector(3 downto 0);
    type t_r2  is array (0 to 2047) of std_logic_vector(1 downto 0);
    subtype t_bits is std_logic_vector(0 to 4095);
    function f_r8(v : t_bits) return t_r8 is
        variable r : t_r8;
    begin
        for i in 0 to 511 loop r(i) := v(8 * i to 8 * i + 7); end loop;
        return r;
    end function;
    function f_r4(v : t_bits) return t_r4 is
        variable r : t_r4;
    begin
        for i in 0 to 1023 loop r(i) := v(4 * i to 4 * i + 3); end loop;
        return r;
    end function;
    function f_r2(v : t_bits) return t_r2 is
        variable r : t_r2;
    begin
        for i in 0 to 2047 loop r(i) := v(2 * i to 2 * i + 1); end loop;
        return r;
    end function;
    function f_r16(v : t_bits) return t_r16 is
        variable r : t_r16;
    begin
        for i in 0 to 255 loop r(i) := v(16 * i to 16 * i + 15); end loop;
        return r;
    end function;
    -- the finer noise -> how wide the white edge is there (0 .. 31): nothing, then faster and faster
    function f_edge(v : unsigned(5 downto 0)) return unsigned is
        type t_ed is array (0 to 63) of unsigned(4 downto 0);
        variable r : t_ed;
        variable x : integer;
    begin
        for i in 0 to 63 loop
            x := (16 * i + 8 - 338) * 100 / 465;                                -- per cent of the way up
            if x < 0 then x := 0; elsif x > 100 then x := 100; end if;
            r(i) := to_unsigned((x * (30 + 7 * x / 10) * 31 + 5000) / 10000, 5);
        end loop;
        return r(to_integer(v));
    end function;
    -- the runs on weathered paper: 32 columns of 32 pixels of 1080 lines
    function f_run(c : unsigned(4 downto 0)) return unsigned is
        type t_ru is array (0 to 31) of integer range 0 to 15;
        constant r : t_ru := (3, 12, 6, 1, 5, 15, 4, 7, 2, 0, 14, 5, 0, 8, 3, 3, 11, 2, 6, 1, 1, 14, 15, 4, 2, 0, 9, 5, 5, 3, 13, 6);
    begin
        return to_unsigned(r(to_integer(c)), 4);
    end function;
    -- [ tables
    -- the tears: a smooth noise on 64 x 32 points, even columns, even rows
    constant C_T00 : t_bits :=
        x"A9B7AC94634D5795808CA1A3B54A94BA625763869091CC8AA398A8A6C2C4A63E" &
        x"9E8AB2926D7953938473839DA56987B3657080687F99BB708890A6906D8F9C6A" &
        x"9972A0818B79617573B3BF7BC0ABB47F937494877995755B6C887F3D41B4B97B" &
        x"A28A6483928A5E748D9AC0988C887E7E60756C6B80796F4F6F824E716C8CB795" &
        x"B45C5A71705D70836FA0B7585592785F64615B5550384774824A698E8F6C6E98" &
        x"8B414170506C68766F7F7A7F847866565E697D48666E838F57294D547D9B8ECB" &
        x"AE90834D4B6A8B525F597E5649838C71B9BE9B5A76927B96964F59507BB493C4" &
        x"86A37353605A905E5F93726E6CAC826B9F9F8C545F9B748A886A746B75AD8F9D" &
        x"5B567C909BB794917B4A585257707C6A8B3E5691AA919D6A3AAD855344B4C455" &
        x"5A87805598A9A57F947B877376577F8F5B4076847483744B4B947F6B6E86B879" &
        x"98A0B73D73526D8E6B80987A7A505D775E657B4D5C834C486770A25F75548F83" &
        x"88B0B05B6E49738B7A8E658391857A86546D6F636C505B7C818E9686B2857DB6" &
        x"4A6B724C3B3D6D838E5E6395B37E626A735585A8BB735F8E879D91AABB856065" &
        x"6B876D785C8295895E635F819A6E4E696B526D82968C4F99B07A93C3B6878945" &
        x"767B9DAD7689517A5246397C9B61714680522E677B98A19A6E6C91B1B0885278" &
        x"976B80ABACABAEA64D4D60A8C262606972775548737188756F837292A589644C";
    -- the tears: a smooth noise on 64 x 32 points, odd columns, even rows
    constant C_T10 : t_bits :=
        x"A9B3AA814A41709A8098ADB5786DABC36D626C8897ACBC849E95B1BEB0A98732" &
        x"938EAC7D6D647299738395AE8171ABA9646C6F7C8FA3A06B95B093996F978C59" &
        x"83868C7D956A727091B9AC86AFAD90758B7D9681808C61657A836B4B7DCD896B" &
        x"9B7A6A908A6A6D7788AAB1998D91766072795E818281615B76606C706D90A074" &
        x"8E456F746D54757988BC8654777C71676E66515B4942557E614083A16A5C97C0" &
        x"7841536459626F6A878E7B6877816841615A684F73678C7F3E375D6D8896A9D7" &
        x"A68C71495B74755B636C7A575D887567B6BC78528D8A7B9D6E485A4B8AA9A1A9" &
        x"9A9F645F5A6B775A74866D5576966F6497A07D4D748086897C7F6A6E84958FAC" &
        x"50779196A5C2958C5E4951666C727A79693B6A9EA39590516CA05F3D7AAF9665" &
        x"61818778A5A295898778707C687B888E4F547F97757F50457D9D6967769B8B61" &
        x"99A8843A6E6578886B8A8A776841639A7276574B72614A56738C8A86786C8FAE" &
        x"8EA7985570548589767C8A927D6A7A9252736984684E6A787E9C8895956D92A3" &
        x"557B573E4E4281916E4377B0AE8063626459A4BD985D72A48A8FA2C9AE716851" &
        x"728A6F6C659090835655778D8A5C666E6650838A908974ABA87EA7C5A07D614E" &
        x"8A829D9A7B71556A4B444B8C8A61595A664B376C8DA89E9172779FBB926E6D68" &
        x"895F93B4A4A8AE85465896B78B4D626F70574A69837E85686D828AA396706669";
    -- the tears: a smooth noise on 64 x 32 points, even columns, odd rows
    constant C_T01 : t_bits :=
        x"AAA2A5926D6353997A7F89AFA85C8ABD5960686A7D9BCF7DA1A8B0B2A6A59F6B" &
        x"A67AB18C736A597B74A8AF81AE858F948772937C7A9678637B7D955B48B6B15E" &
        x"A698727F8D8A5D85919CB48EAE8A93838A7C757F7F8E76466A7371514CA0B98E" &
        x"A271667E7D6D69847195B9656B806E73627868605C4A5A7171537783787C9592" &
        x"97464D706B616C7F6BA78B83728C8340565670484E4C757861355D6E907B85CD" &
        x"AE5E81584F74786556647C6C5978997393AB8A516B8975908839675974AA95BD" &
        x"959E813C555392525E75866A45898962AEAF8B5760927C95915C4E526BB8BFBD" &
        x"7CA794AE8F756D637B80875D62ADA97889998F605E6B898BA78C90968C746E9B" &
        x"447675839BBEA685794F78617264978662396999AB95765A54AB856453A6C267" &
        x"83839C4C736B82958785946F7458797957587C6D697A6846716F85747059AC8F" &
        x"A3B9B859725B788F848E858B82547A8B546E6B5C5F5B5D586887A985A07A81A3" &
        x"6F818E5457376B738F7B5793A98376676A5C718B976D50868798999CBC856975" &
        x"536B5D4C6381928B7E696E7EAF7A536F7A587997B58359A0A5808CC4B28B7D44" &
        x"72859293697C767F56514787AC52765378553E76858F98988F798DBABF866A62" &
        x"886998AC80A79D824E393FA1C06A675D5D6B35508788986B699592A8A28A7352" &
        x"8F6352A59EA8CEC1968B6CA3B9404463969B9D6881708071796664799B79684A";
    -- the tears: a smooth noise on 64 x 32 points, odd columns, odd rows
    constant C_T11 : t_bits :=
        x"A4A7A47F6157729F768B9CB88A6DACB26961687792AAB47FA99FB4A2A4908857" &
        x"948CAE7879696274829DA898A092A47D8C868279888A68697F9B77717AB88D5B" &
        x"A9786B838D7A6F748CB1ACA4A298806584787A8C768F66518276564881C29F60" &
        x"85666E7C745C757180B790747A86695B73705F61546266816C598A906A839CAD" &
        x"7F33536F685A6E727E94846E7A77674150555B4D5652797E59336B9B815991D1" &
        x"87697453607A77596884705C6F828E49A496735281737A927150675F8DA6A5BA" &
        x"A4866848506C73596882755B718E675CA4B37C507C957D8D6B5C4C5084B3B4B3" &
        x"97ACA09A80696160717E756977BE8E65899A734C73608F919C948E8E885B8D9F" &
        x"4E818884A8C39B81605B667067819592564A80A0979766466DA46E5774AC9661" &
        x"819189457A7C889275867B7164626E915061785678764F4D8198735E6E79A27E" &
        x"ABAC9C40725E7F90817F88856F6A7D96597B5B5062495175719385958A77A1AF" &
        x"638F7154514D7582835B89A0A36D696A59507EA88D4E6B7E928E9AAEA06B6674" &
        x"61804B5F69828D8A65537EA4A074666E6A5B94B5987179B49C7DAECAB1816242" &
        x"8491978A6C746C794D4D5CA38C525A746651567A8CA2989889789FB99C74675D" &
        x"89719A9F929C8C744A4E68A9925A6477595A37539A938F68708D9DAA8D726868" &
        x"6D616F95A5B5CEB37B7889A77942495792A979838374806A6A666D8A7C725A4E";
    -- the ragged edge: a fine noise on 32 x 32 points
    constant C_FINE : t_bits :=
        x"7899999ABA9AAA9BBB964577776667877898889AAAAABBBCDB85445686555677" &
        x"8898789989ABCCDDDB7543368644445657888888789BCCBBB964444566544445" &
        x"35899977878ACBA998644455556443333579BA88889BCBAA9854456656643444" &
        x"346ACB9889AAAAAAA744556766642454357BDCAAAA9877788744457888743454" &
        x"458BDDBBCA8644677654457898753444358ACCBBBA8656777655556788754444" &
        x"34799AABBA97679877766556677555435577789AAAA97799A998876666554434" &
        x"7777679989A9878ACBAAA98776544435788989A989A9889AA989998887765556" &
        x"79BCCCBA9AB989A87656778899A8678889CDEDBA9ABA88754445667ACBB98999" &
        x"89CEFDA99ABA97532345666BECBA9AA989CDECA889BA98543456767ABBAA9998" &
        x"89BCCA87689997543578A878999998778899987656666544458ABAAAA9888878" &
        x"7777777654333344569ABCCBBA8788777887666655554444668ABBBBBA877778" &
        x"99975565567765468889AAABCB976688BA976554457766789987679BCBA8678A" &
        x"DB877644358767898986468BCCB8778BA9876554568888998986569AABB87779" &
        x"67665556678AAAA98887789889A866665555445677899998889AAA9756777655" &
        x"455444467677899889BBBB964446764444444457889999999999998544456654" &
        x"444456789ABA999ABA777765544566656677888ABBAAA99BCB86556666566777";
    -- the letters ABCEHIKLMNORSTXY, 16 x 16 points each, even rows
    constant C_L0 : t_bits :=
        x"00155500007FFD0001BFFE4002FEBF8007FD7FD00BFBEFE02BFAAFE87FF00FFD" &
        x"155555001FFFFFE01FF81FE41FFAAFE01FFFFEA01FF81BF81FFAAFF81FFFFE95" &
        x"0015544016FFFFE02FFD5FFD7FE405507FE400006FF547F90FFFBFF805ABFA40" &
        x"155555541FFFFFE01FF955541FFAAA801FFFFF801FF800001FFBFFF01FFFFFF0" &
        x"555415556FE41BF96FE41BF96FEAABF96FFFFFF96FF00FF96FE41BF93FF00FFC" &
        x"00555400002FF400002FF400002FF400002FF400002FF400002FF400002FF400" &
        x"555415556FE47FF06FE6FF806FEBF9406FFFFD406FFEFF806FE4AFE43FF01FFD" &
        x"155500000BFD00000BFD00000BFD00000BFD00000BFD00000BFFFFF00BFFFFF0" &
        x"555005557FF41FFD7FFC7FFD7FFFFFFD7FFFFFFD7F9FF6FD7F9696FD7FC003FD" &
        x"555415556FFD4BF96FFF8BF96FFFEBF96FFFFFF96FE3FFF96FE1BFF93FE02FFC" &
        x"0015540007FFFFD02FF96FE87FE01BFD7FE00BFD6FF41BF91FFFFFF401AFFA40" &
        x"155555001FFFFFE41FF81FF81FF96FF41FFFFED01FFAFF801FF87FE41FF85FFD" &
        x"055555500BFFFFE41FF555541FFEAA541BFFFFF400055BF92AAAAFF805AFFA94" &
        x"555555557FFFFFF8556FF555002FF400002FF400002FF400002FF400002FF400" &
        x"555415551FFD7FF407FFFFD001BFFE40007FFD4002BFFF801BFDBFE47FF82FFD" &
        x"555415552FE87FF40BFEBFC001FFFE40006FE800002FF400002FF400002FF400";
    -- the letters ABCEHIKLMNORSTXY, 16 x 16 points each, odd rows
    constant C_L1 : t_bits :=
        x"007FFC0000BFFE0001FEBF4006FD7F900BF96FA01FFFFFF42FF00FF855500555" &
        x"1FFFFE801FFAAFE41FF81FE41FFFFF401FFAAFF81FF81BF91FFFFFF515555540" &
        x"05AFFA401BFFBFF86FF407F97FE400007FE405502FF95FF906FFFFE000155400" &
        x"1FFFFFE01FFBFFE01FF800001FFFFF801FFAAA801FF955541FFFFFE415555554" &
        x"3FF00FFC6FE41BF96FF00FF96FFFFFF96FEAABF96FE41BF96FE41BF955541555" &
        x"002FF400002FF400002FF400002FF400002FF400002FF400002FF40000555400" &
        x"3FF02FFC6FE4FFD46FE6FE006FFFF5406FFFFA006FF5FFD46FE47FF855541555" &
        x"0BFD00000BFD00000BFD00000BFD00000BFD00000BFD55540BFFFFE415555554" &
        x"7FE00BFD7FE82FFD7FFE7FFD7FFFFFFD7F9FF6FD7F97D6FD7F9146FD55500555" &
        x"3FF80BFC6FFE0BF96FFFCBF96FFFFFF96FEBFFF96FE1FFF96FE07FF955541555" &
        x"01AFFA401FFFEFF46FF01BF97FE00BFD7FE01BFD2BE96FE807BFFED000155400" &
        x"1FFFFE901FFAAFF41FF80FF81FFBEFF41FFFFE401FF8FFD41FF86FF815555555" &
        x"05AFFA501FFAAAA42FE550000BFFFFF015AAAFF815555BF81BFFFFE405555500" &
        x"7FFFFFF87FEFFFF8002FF400002FF400002FF400002FF400002FF40000555400" &
        x"3FF82FFC0AFEBFA001FFFF40007FFD0001FFFF0017FFFFD42FF96FF855541555" &
        x"7FF42FFC1BFCAFE003FFFF4000BFFD00002FF400002FF400002FF40000555400";
    -- the colours, 32 for each of the poster sets: light (6), Cb (5), Cr (5)
    constant C_COL : t_bits :=
        x"CAC4A3067B684FAA678A97A7C7C4FBE1207F589BB7E5FBE1F7E1F7E0F7E0F401" &
        x"2FE137E143C24FC25BC267A377A38384EFC1CFE0AFE08FE06C00500030001000" &
        x"FBE0C3C48BC753AA53AA8BC7C7C4FFE010004FAAA7A6FBE0F7E1F7E0F7E0F401" &
        x"2FE137E143C24FC25BC267A377A38384EFC1CFE0AFE08FE06C00500030001000" &
        x"1040485D8479C076744AA007CFE4FBC10C2034837C29CC78F7E1F7E0F7E0F401" &
        x"2FE137E143C24FC25BC267A377A38384EFC1CFE0AFE08FE06C00500030001000" &
        x"BFA29FC183E0601F841EA7FFC3E0E3C13C00801FAFA3E7C1F7E1F7E0F7E0F401" &
        x"2FE137E143C24FC25BC267A377A38384EFC1CFE0AFE08FE06C00500030001000" &
        x"F800A8005C000C0014006000AC00FC000C005800B400FC00F7E1F7E0F7E0F401" &
        x"2FE137E143C24FC25BC267A377A38384EFC1CFE0AFE08FE06C00500030001000" &
        x"F800A8005C000C0014006000AC00FC000C005800B400FC00F7E1F7E0F7E0F401" &
        x"2FE137E143C24FC25BC267A377A38384EFC1CFE0AFE08FE06C00500030001000" &
        x"F800A8005C000C0014006000AC00FC000C005800B400FC00F7E1F7E0F7E0F401" &
        x"2FE137E143C24FC25BC267A377A38384EFC1CFE0AFE08FE06C00500030001000" &
        x"F800A8005C000C0014006000AC00FC000C005800B400FC00F7E1F7E0F7E0F401" &
        x"2FE137E143C24FC25BC267A377A38384EFC1CFE0AFE08FE06C00500030001000";
    -- ] tables
    constant C_R00 : t_r8  := f_r8(C_T00);
    constant C_R10 : t_r8  := f_r8(C_T10);
    constant C_R01 : t_r8  := f_r8(C_T01);
    constant C_R11 : t_r8  := f_r8(C_T11);
    constant C_RFN : t_r4  := f_r4(C_FINE);
    constant C_RL0 : t_r2  := f_r2(C_L0);
    constant C_RL1 : t_r2  := f_r2(C_L1);
    constant C_RCO : t_r16 := f_r16(C_COL);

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
    --| .in  p12 7
    --| .in  n 8                 ; cells counted beyond the line, 0 .. 512
    --| .in  qq 9                ; the lower half of the last product
    --| .in  cls 10              ; 0 = 1080 lines, 1 = 720, 2 = 576, 3 = 480; + 4 when interlaced
    --| .in  ft 11               ; sixtieths of a second in a field: 1 or 2
    --| .out x 8 4
    --| .out thr 8 3
    --| .out low 8 2
    --| .out g 8 1
    --| .out set 8 0
    --| .out off 7 4             ; done: the memory goes to the picture
    --| .out cam 7 3
    --| .out nc 7 2
    --| .out fc 7 1
    --| .out ih 7 0
    --| .out i1 6 0
    --| .out i2 6 1
    --| .out i3 6 2
    --|
    --| ; time in sixtieths of a second
    --| start:  ld   fc
    --|         add  <ft
    --|         st   fc
    --|         st   >fc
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
    --|         st   s
    --|         ld   t
    --|         shr  4
    --|         st   r
    --|         ld   t
    --|         sub  r
    --|         st   r
    --|         shr  2                   ; the inks change at a quarter, a half, three quarters of it
    --|         st   t
    --|         add  s
    --|         st   >i1
    --|         add  t
    --|         st   >i2
    --|         add  t
    --|         st   >i3
    --|
    --| ; gain y = 2^27 / r: one step of Newton's a field, y (2 - r y)
    --|         ld   y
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
    --|         ld   y
    --|         mul  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   y
    --|         sub  c4096
    --|         jp   nw1
    --|         ld   c4096
    --|         st   y
    --| nw1:    ld   y
    --|         st   >g
    --|         ld   h6                  ; camera strength in 64 steps, and what is left
    --|         add  c256
    --|         st   >cam
    --|         ld   c7fff
    --|         sub  h6
    --|         st   t
    --|         add  c256
    --|         st   >nc
    --|         ld   r                   ; the light has to be a sixteenth beyond a level to count against the map; further with less camera
    --|         shr  4
    --|         st   s
    --|         ld   t
    --|         sub  s
    --|         jp   ih1
    --|         ld   s
    --|         st   t
    --| ih1:    ld   t
    --|         st   >ih
    --|
    --| ; K5: which posters. K1, K2, P12 glide
    --|         ld   h5
    --|         mul  c10
    --|         st   >set
    --|         ld   h
    --|         sub  e1
    --|         shr  3
    --|         add  e1
    --|         st   e1
    --|         ld   h+1
    --|         sub  e2
    --|         shr  3
    --|         add  e2
    --|         st   e2
    --|         ld   h5+3
    --|         sub  ep
    --|         shr  3
    --|         add  ep
    --|         st   ep
    --|
    --| ; K1, tear size: q1 = points of the tile a pixel of 1080 lines, x 2^21. The middle of the screen stays where it is
    --|         ld   e1
    --|         mul  e1
    --|         st   t
    --|         mul  k1b
    --|         add  t
    --|         add  k1a
    --|         st   q1
    --|         ld   <cls
    --|         st   cl
    --|         st   >x
    --|         ld   q1
    --|         mul  tdu[x]
    --|         st   pdu
    --|         ld   q1
    --|         mul  tux[x]
    --|         st   t
    --|         ld   ku0
    --|         sub  t
    --|         sub  t
    --|         st   pu0
    --|         ld   q1
    --|         mul  kv1
    --|         add  q1
    --|         st   t
    --|         ld   kv0
    --|         sub  t
    --|         st   pv0
    --|         ld   q1
    --|         mul  tdv[x]
    --|         st   pdv
    --|
    --| ; K2, print size: qh = dots a pixel x 2^19, qz = 1 / the size of the letters x 2^15
    --|         ld   e2
    --|         mul  e2
    --|         st   t2
    --|         mul  kh2
    --|         add  t2
    --|         sub  e2
    --|         add  kh0
    --|         st   qh
    --|         ld   t2
    --|         mul  kz2
    --|         add  t2
    --|         sub  e2
    --|         add  c7fff
    --|         st   qz
    --|         ld   qh
    --|         mul  tpc[x]
    --|         st   ppc
    --|         ld   qh
    --|         mul  tps[x]
    --|         st   t
    --|         ld   zero
    --|         sub  t
    --|         st   pps
    --|         ld   qh
    --|         mul  tlc[x]
    --|         st   lc
    --|         ld   qh
    --|         mul  tls[x]
    --|         st   ls
    --|         ld   qz
    --|         mul  tts[x]
    --|         st   pts
    --|         ld   qz
    --|         mul  tty[x]
    --|         st   pty
    --|         ld   cl                  ; interlaced: two lines at a time
    --|         sub  four
    --|         jn   prog
    --|         ld   lc
    --|         add  lc
    --|         st   lc
    --|         ld   ls
    --|         add  ls
    --|         st   ls
    --|         ld   pty
    --|         add  pty
    --|         st   pty
    --|         ld   pdv
    --|         add  pdv
    --|         st   pdv
    --| prog:   ld   ppc                 ; from the end of a line to the start of the next: the line's step less the line's length
    --|         mul  tm[x]
    --|         ld   <qq
    --|         st   t
    --|         ld   ls
    --|         sub  t
    --|         st   pcu
    --|         ld   pps
    --|         mul  tm[x]
    --|         ld   <qq
    --|         st   t
    --|         ld   lc
    --|         sub  t
    --|         st   pcv
    --|
    --| ; P12: p = 1.12 P12 - .04 (16384 = 1); each layer is reached .17 after the one above it. K4: every level swings by itself
    --|         ld   ep
    --|         shr  1
    --|         st   t
    --|         ld   ep
    --|         mul  c06
    --|         add  t
    --|         sub  c655
    --|         st   p
    --|         shr  2
    --|         add  p
    --|         sub  c8356
    --|         st   xk                  ; 1.25 p - .17 k
    --|         ld   ep                  ; the last eighth of the way tears faster: a few scraps at the end, whatever the picture is
    --|         sub  c288
    --|         jp   ex1
    --|         ld   zero
    --| ex1:    shr  5
    --|         st   ex
    --|         ld   p                   ; K3; no white before the first tear
    --|         sub  c164
    --|         jn   wh0
    --|         ld   h+2
    --|         shr  10
    --|         add  c32
    --|         jmp  wh1
    --| wh0:    ld   zero
    --| wh1:    st   pk3
    --|         ld   h+3
    --|         mul  kwb
    --|         st   k4
    --|         ld   three
    --| thl:    st   xv
    --|         st   >x
    --|         ld   fc
    --|         mul  wr[x]
    --|         ld   <qq
    --|         add  wo[x]
    --|         st   s                   ; the angle; a sine from a parabola
    --|         ld   s
    --|         jp   th1
    --|         ld   zero
    --|         sub  s
    --|         sub  one
    --| th1:    st   t
    --|         ld   c7fff
    --|         sub  t
    --|         mul  s
    --|         st   s
    --|         ld   k4
    --|         mul  s
    --|         st   s
    --|         ld   xk
    --|         jp   th2
    --|         ld   zero
    --| th2:    st   t
    --|         sub  c4000
    --|         jn   th3
    --|         ld   c4000
    --|         st   t
    --| th3:    ld   t
    --|         mul  c2376
    --|         add  s
    --|         add  ex
    --|         add  cth
    --|         st   pth[x]
    --|         ld   xk
    --|         add  c2785
    --|         st   xk
    --|         ld   xv
    --|         sub  one
    --|         jp   thl
    --|         st   >off
    --| halt:   jmp  halt
    --|
    --| .data
    --| .align 4
    --| h:      0, 0, 0, 0
    --| h5:     0
    --| h6:     32736
    --|         0, 0
    --| st:     512, 512, 512, 512
    --| tg:     4096, 4096
    --| us:     4096, 4096
    --| ; by timing class: 1080, 720, 576, 480 lines
    --| tdu:    4096, 6144, 8192, 8192            ; 8 pixels
    --| tux:    31296, 31584, 24192, 24192        ; from the middle to where the first eight begin
    --| tdv:    1270, 1905, 2381, 2857            ; a line
    --| tpc:    7696, 11543, 15391, 15391         ; the dots' screen is turned by .35 of a radian: a pixel, a line
    --| tps:    2809, 4214, 5618, 5618
    --| tlc:    7696, 11543, 14429, 17315
    --| tls:    2809, 4214, 5267, 6320
    --| tts:    4164, 6245, 8327, 8327            ; letters: a pixel, a line
    --| tty:    4164, 6245, 7807, 9368
    --| tm:     1965, 1325, 765, 765              ; clocks a line's steps run: its pixels + C_P - 7
    --| wr:     54, 66, 78, 90
    --| wo:     64080, 55432, 46784, 38137
    --| r:      23000
    --| y:      5836
    --| ph:     0
    --| fc:     0
    --| e1:     19642
    --| e2:     9821
    --| ep:     18000
    --| xv:     0
    --| t:      0
    --| t2:     0
    --| s:      0
    --| p:      0
    --| xk:     0
    --| k4:     0
    --| q1:     0
    --| qh:     0
    --| qz:     0
    --| lc:     0
    --| ls:     0
    --| cl:     0
    --| zero:   0
    --| one:    1
    --| three:  3
    --| four:   4
    --| c10:    10
    --| c32:    32
    --| c64:    64
    --| c128:   128
    --| c164:   164
    --| c256:   256
    --| c512:   512
    --| c06:    3932
    --| c2048:  2048
    --| c4096:  4096
    --| cmax:   25952
    --| c4000:  16#4000#
    --| c7fff:  16#7FFF#
    --| ; what the picture reads by itself while the processor rests
    --| .align 448
    --| pth:    0, 0, 0, 0                        ; the four levels
    --|         0
    --| pk3:    0
    --| pdu:    0
    --|         0
    --|         29286, 55501, 40141, 61850, 34406, 50176, 44851, 58982     ; where the rows of letters start
    --| pdv:    0
    --| pv0:    0
    --| pcu:    0
    --| pcv:    0
    --| ppc:    0
    --| pps:    0
    --| pty:    0
    --|         0, 0, 0, 0, 0
    --| pu0:    0
    --|         0
    --| pts:    0
    --| c288:   28800
    --| k1a:    13526
    --| k1b:    20198
    --| ku0:    34398
    --| kv0:    3408
    --| kv1:    20172
    --| kh0:    30828
    --| kh2:    -5361
    --| kz2:    -10815
    --| kwb:    2787
    --| cth:    322
    --| c655:   655
    --| c8356:  8356
    --| c2785:  2785
    --| c2376:  2376
    --| ex:     0
    --
    signal r_pm : t_pm := (
        -- <<< made from the lines above
        x"0197",  -- 000 start  ld   fc
        x"120B",  -- 001        add  <ft
        x"8197",  -- 002        st   fc
        x"8282",  -- 003        st   >fc
        x"01AA",  -- 004        ld   three
        x"819B",  -- 005 hold   st   xv
        x"8310",  -- 006        st   >x
        x"0E00",  -- 007        ld   <k1[x]
        x"3D54",  -- 008        sub  h[x]
        x"819C",  -- 009        st   t
        x"E00D",  -- 010        jp   hold1
        x"01A8",  -- 011        ld   zero
        x"319C",  -- 012        sub  t
        x"31AF",  -- 013 hold1  sub  c128
        x"D011",  -- 014        jn   hold2
        x"0E00",  -- 015        ld   <k1[x]
        x"8D54",  -- 016        st   h[x]
        x"0E04",  -- 017 hold2  ld   <k5[x]
        x"3D58",  -- 018        sub  h5[x]
        x"819C",  -- 019        st   t
        x"E017",  -- 020        jp   hold3
        x"01A8",  -- 021        ld   zero
        x"319C",  -- 022        sub  t
        x"31AF",  -- 023 hold3  sub  c128
        x"D01B",  -- 024        jn   hold4
        x"0E04",  -- 025        ld   <k5[x]
        x"8D58",  -- 026        st   h5[x]
        x"019B",  -- 027 hold4  ld   xv
        x"31A9",  -- 028        sub  one
        x"E005",  -- 029        jp   hold
        x"0196",  -- 030        ld   ph
        x"501C",  -- 031        shr  14
        x"8310",  -- 032        st   >x                  ; bit 0: which bound, bit 1: in
        x"0208",  -- 033        ld   <n
        x"31AE",  -- 034        sub  c64                 ; 64 of the 3,440 cells counted are enough
        x"819C",  -- 035        st   t
        x"0196",  -- 036        ld   ph
        x"D030",  -- 037        jn   lin
        x"019C",  -- 038        ld   t
        x"D041",  -- 039        jn   lno
        x"0560",  -- 040        ld   tg[b]
        x"3D5C",  -- 041        sub  st[x]
        x"8560",  -- 042        st   tg[b]
        x"31B4",  -- 043        sub  c2048
        x"E03B",  -- 044        jp   lyes
        x"01B4",  -- 045        ld   c2048
        x"8560",  -- 046        st   tg[b]
        x"C041",  -- 047        jmp  lno
        x"019C",  -- 048 lin    ld   t
        x"1208",  -- 049        add  <n
        x"E041",  -- 050        jp   lno
        x"0160",  -- 051        ld   tg
        x"1161",  -- 052        add  tg+1
        x"1D5C",  -- 053        add  st[x]
        x"31B6",  -- 054        sub  cmax                ; never closer together than 0.21
        x"E041",  -- 055        jp   lno
        x"0560",  -- 056        ld   tg[b]
        x"1D5C",  -- 057        add  st[x]
        x"8560",  -- 058        st   tg[b]
        x"0D5C",  -- 059 lyes   ld   st[x]
        x"31B5",  -- 060        sub  c4096
        x"E043",  -- 061        jp   lnext
        x"0D5C",  -- 062        ld   st[x]
        x"1D5C",  -- 063        add  st[x]
        x"C042",  -- 064        jmp  lset
        x"01B2",  -- 065 lno    ld   c512
        x"8D5C",  -- 066 lset   st   st[x]
        x"0196",  -- 067 lnext  ld   ph                  ; the line for the next count
        x"11B7",  -- 068        add  c4000
        x"8196",  -- 069        st   ph
        x"501C",  -- 070        shr  14
        x"8310",  -- 071        st   >x
        x"0196",  -- 072        ld   ph
        x"D04C",  -- 073        jn   lin2
        x"0560",  -- 074        ld   tg[b]
        x"C04E",  -- 075        jmp  lthr
        x"0560",  -- 076 lin2   ld   tg[b]
        x"1D5C",  -- 077        add  st[x]
        x"8308",  -- 078 lthr   st   >thr
        x"0160",  -- 079        ld   tg
        x"3162",  -- 080        sub  us
        x"5006",  -- 081        shr  3
        x"1162",  -- 082        add  us
        x"8162",  -- 083        st   us
        x"0161",  -- 084        ld   tg+1
        x"3163",  -- 085        sub  us+1
        x"5006",  -- 086        shr  3
        x"1163",  -- 087        add  us+1
        x"8163",  -- 088        st   us+1
        x"01B8",  -- 089        ld   c7fff
        x"3162",  -- 090        sub  us
        x"3163",  -- 091        sub  us+1
        x"819C",  -- 092        st   t
        x"500A",  -- 093        shr  5
        x"1162",  -- 094        add  us
        x"8304",  -- 095        st   >low
        x"819E",  -- 096        st   s
        x"019C",  -- 097        ld   t
        x"5008",  -- 098        shr  4
        x"8194",  -- 099        st   r
        x"019C",  -- 100        ld   t
        x"3194",  -- 101        sub  r
        x"8194",  -- 102        st   r
        x"5004",  -- 103        shr  2                   ; the inks change at a quarter, a half, three quarters of it
        x"819C",  -- 104        st   t
        x"119E",  -- 105        add  s
        x"8241",  -- 106        st   >i1
        x"119C",  -- 107        add  t
        x"8242",  -- 108        st   >i2
        x"119C",  -- 109        add  t
        x"8244",  -- 110        st   >i3
        x"0195",  -- 111        ld   y
        x"4194",  -- 112        mul  r
        x"819C",  -- 113        st   t
        x"01B5",  -- 114        ld   c4096
        x"319C",  -- 115        sub  t
        x"819C",  -- 116        st   t
        x"119C",  -- 117        add  t
        x"819C",  -- 118        st   t
        x"119C",  -- 119        add  t
        x"819C",  -- 120        st   t
        x"119C",  -- 121        add  t
        x"819C",  -- 122        st   t
        x"0195",  -- 123        ld   y
        x"419C",  -- 124        mul  t
        x"819C",  -- 125        st   t
        x"119C",  -- 126        add  t
        x"819C",  -- 127        st   t
        x"119C",  -- 128        add  t
        x"8195",  -- 129        st   y
        x"31B5",  -- 130        sub  c4096
        x"E086",  -- 131        jp   nw1
        x"01B5",  -- 132        ld   c4096
        x"8195",  -- 133        st   y
        x"0195",  -- 134 nw1    ld   y
        x"8302",  -- 135        st   >g
        x"0159",  -- 136        ld   h6                  ; camera strength in 64 steps, and what is left
        x"11B1",  -- 137        add  c256
        x"8288",  -- 138        st   >cam
        x"01B8",  -- 139        ld   c7fff
        x"3159",  -- 140        sub  h6
        x"819C",  -- 141        st   t
        x"11B1",  -- 142        add  c256
        x"8284",  -- 143        st   >nc
        x"0194",  -- 144        ld   r                   ; the light has to be a sixteenth beyond a level to count against the map; further with less camera
        x"5008",  -- 145        shr  4
        x"819E",  -- 146        st   s
        x"019C",  -- 147        ld   t
        x"319E",  -- 148        sub  s
        x"E098",  -- 149        jp   ih1
        x"019E",  -- 150        ld   s
        x"819C",  -- 151        st   t
        x"019C",  -- 152 ih1    ld   t
        x"8281",  -- 153        st   >ih
        x"0158",  -- 154        ld   h5
        x"41AC",  -- 155        mul  c10
        x"8301",  -- 156        st   >set
        x"0154",  -- 157        ld   h
        x"3198",  -- 158        sub  e1
        x"5006",  -- 159        shr  3
        x"1198",  -- 160        add  e1
        x"8198",  -- 161        st   e1
        x"0155",  -- 162        ld   h+1
        x"3199",  -- 163        sub  e2
        x"5006",  -- 164        shr  3
        x"1199",  -- 165        add  e2
        x"8199",  -- 166        st   e2
        x"015B",  -- 167        ld   h5+3
        x"319A",  -- 168        sub  ep
        x"5006",  -- 169        shr  3
        x"119A",  -- 170        add  ep
        x"819A",  -- 171        st   ep
        x"0198",  -- 172        ld   e1
        x"4198",  -- 173        mul  e1
        x"819C",  -- 174        st   t
        x"41E1",  -- 175        mul  k1b
        x"119C",  -- 176        add  t
        x"11E0",  -- 177        add  k1a
        x"81A2",  -- 178        st   q1
        x"020A",  -- 179        ld   <cls
        x"81A7",  -- 180        st   cl
        x"8310",  -- 181        st   >x
        x"01A2",  -- 182        ld   q1
        x"4D64",  -- 183        mul  tdu[x]
        x"81C6",  -- 184        st   pdu
        x"01A2",  -- 185        ld   q1
        x"4D68",  -- 186        mul  tux[x]
        x"819C",  -- 187        st   t
        x"01E2",  -- 188        ld   ku0
        x"319C",  -- 189        sub  t
        x"319C",  -- 190        sub  t
        x"81DC",  -- 191        st   pu0
        x"01A2",  -- 192        ld   q1
        x"41E4",  -- 193        mul  kv1
        x"11A2",  -- 194        add  q1
        x"819C",  -- 195        st   t
        x"01E3",  -- 196        ld   kv0
        x"319C",  -- 197        sub  t
        x"81D1",  -- 198        st   pv0
        x"01A2",  -- 199        ld   q1
        x"4D6C",  -- 200        mul  tdv[x]
        x"81D0",  -- 201        st   pdv
        x"0199",  -- 202        ld   e2
        x"4199",  -- 203        mul  e2
        x"819D",  -- 204        st   t2
        x"41E6",  -- 205        mul  kh2
        x"119D",  -- 206        add  t2
        x"3199",  -- 207        sub  e2
        x"11E5",  -- 208        add  kh0
        x"81A3",  -- 209        st   qh
        x"019D",  -- 210        ld   t2
        x"41E7",  -- 211        mul  kz2
        x"119D",  -- 212        add  t2
        x"3199",  -- 213        sub  e2
        x"11B8",  -- 214        add  c7fff
        x"81A4",  -- 215        st   qz
        x"01A3",  -- 216        ld   qh
        x"4D70",  -- 217        mul  tpc[x]
        x"81D4",  -- 218        st   ppc
        x"01A3",  -- 219        ld   qh
        x"4D74",  -- 220        mul  tps[x]
        x"819C",  -- 221        st   t
        x"01A8",  -- 222        ld   zero
        x"319C",  -- 223        sub  t
        x"81D5",  -- 224        st   pps
        x"01A3",  -- 225        ld   qh
        x"4D78",  -- 226        mul  tlc[x]
        x"81A5",  -- 227        st   lc
        x"01A3",  -- 228        ld   qh
        x"4D7C",  -- 229        mul  tls[x]
        x"81A6",  -- 230        st   ls
        x"01A4",  -- 231        ld   qz
        x"4D80",  -- 232        mul  tts[x]
        x"81DE",  -- 233        st   pts
        x"01A4",  -- 234        ld   qz
        x"4D84",  -- 235        mul  tty[x]
        x"81D6",  -- 236        st   pty
        x"01A7",  -- 237        ld   cl                  ; interlaced: two lines at a time
        x"31AB",  -- 238        sub  four
        x"D0FC",  -- 239        jn   prog
        x"01A5",  -- 240        ld   lc
        x"11A5",  -- 241        add  lc
        x"81A5",  -- 242        st   lc
        x"01A6",  -- 243        ld   ls
        x"11A6",  -- 244        add  ls
        x"81A6",  -- 245        st   ls
        x"01D6",  -- 246        ld   pty
        x"11D6",  -- 247        add  pty
        x"81D6",  -- 248        st   pty
        x"01D0",  -- 249        ld   pdv
        x"11D0",  -- 250        add  pdv
        x"81D0",  -- 251        st   pdv
        x"01D4",  -- 252 prog   ld   ppc                 ; from the end of a line to the start of the next: the line's step less the line's length
        x"4D88",  -- 253        mul  tm[x]
        x"0209",  -- 254        ld   <qq
        x"819C",  -- 255        st   t
        x"01A6",  -- 256        ld   ls
        x"319C",  -- 257        sub  t
        x"81D2",  -- 258        st   pcu
        x"01D5",  -- 259        ld   pps
        x"4D88",  -- 260        mul  tm[x]
        x"0209",  -- 261        ld   <qq
        x"819C",  -- 262        st   t
        x"01A5",  -- 263        ld   lc
        x"319C",  -- 264        sub  t
        x"81D3",  -- 265        st   pcv
        x"019A",  -- 266        ld   ep
        x"5002",  -- 267        shr  1
        x"819C",  -- 268        st   t
        x"019A",  -- 269        ld   ep
        x"41B3",  -- 270        mul  c06
        x"119C",  -- 271        add  t
        x"31EA",  -- 272        sub  c655
        x"819F",  -- 273        st   p
        x"5004",  -- 274        shr  2
        x"119F",  -- 275        add  p
        x"31EB",  -- 276        sub  c8356
        x"81A0",  -- 277        st   xk                  ; 1.25 p - .17 k
        x"019A",  -- 278        ld   ep                  ; the last eighth of the way tears faster: a few scraps at the end, whatever the picture is
        x"31DF",  -- 279        sub  c288
        x"E11A",  -- 280        jp   ex1
        x"01A8",  -- 281        ld   zero
        x"500A",  -- 282 ex1    shr  5
        x"81EE",  -- 283        st   ex
        x"019F",  -- 284        ld   p                   ; K3; no white before the first tear
        x"31B0",  -- 285        sub  c164
        x"D123",  -- 286        jn   wh0
        x"0156",  -- 287        ld   h+2
        x"5014",  -- 288        shr  10
        x"11AD",  -- 289        add  c32
        x"C124",  -- 290        jmp  wh1
        x"01A8",  -- 291 wh0    ld   zero
        x"81C5",  -- 292 wh1    st   pk3
        x"0157",  -- 293        ld   h+3
        x"41E8",  -- 294        mul  kwb
        x"81A1",  -- 295        st   k4
        x"01AA",  -- 296        ld   three
        x"819B",  -- 297 thl    st   xv
        x"8310",  -- 298        st   >x
        x"0197",  -- 299        ld   fc
        x"4D8C",  -- 300        mul  wr[x]
        x"0209",  -- 301        ld   <qq
        x"1D90",  -- 302        add  wo[x]
        x"819E",  -- 303        st   s                   ; the angle; a sine from a parabola
        x"019E",  -- 304        ld   s
        x"E135",  -- 305        jp   th1
        x"01A8",  -- 306        ld   zero
        x"319E",  -- 307        sub  s
        x"31A9",  -- 308        sub  one
        x"819C",  -- 309 th1    st   t
        x"01B8",  -- 310        ld   c7fff
        x"319C",  -- 311        sub  t
        x"419E",  -- 312        mul  s
        x"819E",  -- 313        st   s
        x"01A1",  -- 314        ld   k4
        x"419E",  -- 315        mul  s
        x"819E",  -- 316        st   s
        x"01A0",  -- 317        ld   xk
        x"E140",  -- 318        jp   th2
        x"01A8",  -- 319        ld   zero
        x"819C",  -- 320 th2    st   t
        x"31B7",  -- 321        sub  c4000
        x"D145",  -- 322        jn   th3
        x"01B7",  -- 323        ld   c4000
        x"819C",  -- 324        st   t
        x"019C",  -- 325 th3    ld   t
        x"41ED",  -- 326        mul  c2376
        x"119E",  -- 327        add  s
        x"11EE",  -- 328        add  ex
        x"11E9",  -- 329        add  cth
        x"8DC0",  -- 330        st   pth[x]
        x"01A0",  -- 331        ld   xk
        x"11EC",  -- 332        add  c2785
        x"81A0",  -- 333        st   xk
        x"019B",  -- 334        ld   xv
        x"31A9",  -- 335        sub  one
        x"E129",  -- 336        jp   thl
        x"8290",  -- 337        st   >off
        x"C152",  -- 338 halt   jmp  halt
        x"0000",  -- 339
        x"0000",  -- 340 h      0, 0, 0, 0
        x"0000",  -- 341        0, 0, 0, 0
        x"0000",  -- 342        0, 0, 0, 0
        x"0000",  -- 343        0, 0, 0, 0
        x"0000",  -- 344 h5     0
        x"7FE0",  -- 345 h6     32736
        x"0000",  -- 346        0, 0
        x"0000",  -- 347        0, 0
        x"0200",  -- 348 st     512, 512, 512, 512
        x"0200",  -- 349        512, 512, 512, 512
        x"0200",  -- 350        512, 512, 512, 512
        x"0200",  -- 351        512, 512, 512, 512
        x"1000",  -- 352 tg     4096, 4096
        x"1000",  -- 353        4096, 4096
        x"1000",  -- 354 us     4096, 4096
        x"1000",  -- 355        4096, 4096
        x"1000",  -- 356 tdu    4096, 6144, 8192, 8192
        x"1800",  -- 357        4096, 6144, 8192, 8192
        x"2000",  -- 358        4096, 6144, 8192, 8192
        x"2000",  -- 359        4096, 6144, 8192, 8192
        x"7A40",  -- 360 tux    31296, 31584, 24192, 24192
        x"7B60",  -- 361        31296, 31584, 24192, 24192
        x"5E80",  -- 362        31296, 31584, 24192, 24192
        x"5E80",  -- 363        31296, 31584, 24192, 24192
        x"04F6",  -- 364 tdv    1270, 1905, 2381, 2857
        x"0771",  -- 365        1270, 1905, 2381, 2857
        x"094D",  -- 366        1270, 1905, 2381, 2857
        x"0B29",  -- 367        1270, 1905, 2381, 2857
        x"1E10",  -- 368 tpc    7696, 11543, 15391, 15391
        x"2D17",  -- 369        7696, 11543, 15391, 15391
        x"3C1F",  -- 370        7696, 11543, 15391, 15391
        x"3C1F",  -- 371        7696, 11543, 15391, 15391
        x"0AF9",  -- 372 tps    2809, 4214, 5618, 5618
        x"1076",  -- 373        2809, 4214, 5618, 5618
        x"15F2",  -- 374        2809, 4214, 5618, 5618
        x"15F2",  -- 375        2809, 4214, 5618, 5618
        x"1E10",  -- 376 tlc    7696, 11543, 14429, 17315
        x"2D17",  -- 377        7696, 11543, 14429, 17315
        x"385D",  -- 378        7696, 11543, 14429, 17315
        x"43A3",  -- 379        7696, 11543, 14429, 17315
        x"0AF9",  -- 380 tls    2809, 4214, 5267, 6320
        x"1076",  -- 381        2809, 4214, 5267, 6320
        x"1493",  -- 382        2809, 4214, 5267, 6320
        x"18B0",  -- 383        2809, 4214, 5267, 6320
        x"1044",  -- 384 tts    4164, 6245, 8327, 8327
        x"1865",  -- 385        4164, 6245, 8327, 8327
        x"2087",  -- 386        4164, 6245, 8327, 8327
        x"2087",  -- 387        4164, 6245, 8327, 8327
        x"1044",  -- 388 tty    4164, 6245, 7807, 9368
        x"1865",  -- 389        4164, 6245, 7807, 9368
        x"1E7F",  -- 390        4164, 6245, 7807, 9368
        x"2498",  -- 391        4164, 6245, 7807, 9368
        x"07AD",  -- 392 tm     1965, 1325, 765, 765
        x"052D",  -- 393        1965, 1325, 765, 765
        x"02FD",  -- 394        1965, 1325, 765, 765
        x"02FD",  -- 395        1965, 1325, 765, 765
        x"0036",  -- 396 wr     54, 66, 78, 90
        x"0042",  -- 397        54, 66, 78, 90
        x"004E",  -- 398        54, 66, 78, 90
        x"005A",  -- 399        54, 66, 78, 90
        x"FA50",  -- 400 wo     64080, 55432, 46784, 38137
        x"D888",  -- 401        64080, 55432, 46784, 38137
        x"B6C0",  -- 402        64080, 55432, 46784, 38137
        x"94F9",  -- 403        64080, 55432, 46784, 38137
        x"59D8",  -- 404 r      23000
        x"16CC",  -- 405 y      5836
        x"0000",  -- 406 ph     0
        x"0000",  -- 407 fc     0
        x"4CBA",  -- 408 e1     19642
        x"265D",  -- 409 e2     9821
        x"4650",  -- 410 ep     18000
        x"0000",  -- 411 xv     0
        x"0000",  -- 412 t      0
        x"0000",  -- 413 t2     0
        x"0000",  -- 414 s      0
        x"0000",  -- 415 p      0
        x"0000",  -- 416 xk     0
        x"0000",  -- 417 k4     0
        x"0000",  -- 418 q1     0
        x"0000",  -- 419 qh     0
        x"0000",  -- 420 qz     0
        x"0000",  -- 421 lc     0
        x"0000",  -- 422 ls     0
        x"0000",  -- 423 cl     0
        x"0000",  -- 424 zero   0
        x"0001",  -- 425 one    1
        x"0003",  -- 426 three  3
        x"0004",  -- 427 four   4
        x"000A",  -- 428 c10    10
        x"0020",  -- 429 c32    32
        x"0040",  -- 430 c64    64
        x"0080",  -- 431 c128   128
        x"00A4",  -- 432 c164   164
        x"0100",  -- 433 c256   256
        x"0200",  -- 434 c512   512
        x"0F5C",  -- 435 c06    3932
        x"0800",  -- 436 c2048  2048
        x"1000",  -- 437 c4096  4096
        x"6560",  -- 438 cmax   25952
        x"4000",  -- 439 c4000  16#4000#
        x"7FFF",  -- 440 c7fff  16#7FFF#
        x"0000",  -- 441
        x"0000",  -- 442
        x"0000",  -- 443
        x"0000",  -- 444
        x"0000",  -- 445
        x"0000",  -- 446
        x"0000",  -- 447
        x"0000",  -- 448 pth    0, 0, 0, 0
        x"0000",  -- 449        0, 0, 0, 0
        x"0000",  -- 450        0, 0, 0, 0
        x"0000",  -- 451        0, 0, 0, 0
        x"0000",  -- 452        0
        x"0000",  -- 453 pk3    0
        x"0000",  -- 454 pdu    0
        x"0000",  -- 455        0
        x"7266",  -- 456        29286, 55501, 40141, 61850, 34406, 50176, 44851, 58982
        x"D8CD",  -- 457        29286, 55501, 40141, 61850, 34406, 50176, 44851, 58982
        x"9CCD",  -- 458        29286, 55501, 40141, 61850, 34406, 50176, 44851, 58982
        x"F19A",  -- 459        29286, 55501, 40141, 61850, 34406, 50176, 44851, 58982
        x"8666",  -- 460        29286, 55501, 40141, 61850, 34406, 50176, 44851, 58982
        x"C400",  -- 461        29286, 55501, 40141, 61850, 34406, 50176, 44851, 58982
        x"AF33",  -- 462        29286, 55501, 40141, 61850, 34406, 50176, 44851, 58982
        x"E666",  -- 463        29286, 55501, 40141, 61850, 34406, 50176, 44851, 58982
        x"0000",  -- 464 pdv    0
        x"0000",  -- 465 pv0    0
        x"0000",  -- 466 pcu    0
        x"0000",  -- 467 pcv    0
        x"0000",  -- 468 ppc    0
        x"0000",  -- 469 pps    0
        x"0000",  -- 470 pty    0
        x"0000",  -- 471        0, 0, 0, 0, 0
        x"0000",  -- 472        0, 0, 0, 0, 0
        x"0000",  -- 473        0, 0, 0, 0, 0
        x"0000",  -- 474        0, 0, 0, 0, 0
        x"0000",  -- 475        0, 0, 0, 0, 0
        x"0000",  -- 476 pu0    0
        x"0000",  -- 477        0
        x"0000",  -- 478 pts    0
        x"7080",  -- 479 c288   28800
        x"34D6",  -- 480 k1a    13526
        x"4EE6",  -- 481 k1b    20198
        x"865E",  -- 482 ku0    34398
        x"0D50",  -- 483 kv0    3408
        x"4ECC",  -- 484 kv1    20172
        x"786C",  -- 485 kh0    30828
        x"EB0F",  -- 486 kh2    -5361
        x"D5C1",  -- 487 kz2    -10815
        x"0AE3",  -- 488 kwb    2787
        x"0142",  -- 489 cth    322
        x"028F",  -- 490 c655   655
        x"20A4",  -- 491 c8356  8356
        x"0AE1",  -- 492 c2785  2785
        x"0948",  -- 493 c2376  2376
        x"0000",  -- 494 ex     0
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
    attribute no_rw_check of r_md : signal is true;
    attribute no_rw_check of r_ik : signal is true;
    attribute no_rw_check of r_mv : signal is true;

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
    signal s_ow   : unsigned(9 downto 0) := to_unsigned(430, 10);    -- ENGINE: its own picture at stage C_P - 3 (see p_cam)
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
    signal s_hv   : unsigned(11 downto 0) := to_unsigned(1720, 12);  -- ENGINE: its own scene (see p_pas)
    signal s_flip : std_logic := '0';                                -- ENGINE: light and dark change places
    signal s_mvr  : unsigned(5 downto 0) := (others => '0');         -- the row being written
    signal s_twa  : unsigned(11 downto 0) := (others => '0');        -- ENGINE: a finished cell: its place in the map, its brightness, a strobe
    signal s_twd  : unsigned(11 downto 0) := (others => '0');
    signal s_twv  : std_logic := '0';
    signal t_wv   : std_logic_vector(3 downto 0) := (others => '0');
    signal t_wd   : signed(C_PB downto 0) := (others => '0');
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
    signal c_pc   : unsigned(C_PMA - 1 downto 0) := (others => '0');
    signal c_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal c_ad, c_ra : unsigned(C_PMA - 1 downto 0);
    signal c_xr   : std_logic_vector(1 downto 0) := "00";
    signal c_in, c_m : std_logic_vector(15 downto 0) := (others => '0');
    signal c_a    : signed(16 downto 0) := (others => '0');
    signal c_qq   : unsigned(15 downto 0) := (others => '0');
    signal c_cnt  : unsigned(5 downto 0) := (others => '0');
    signal c_we, c_ow, c_ex, c_mu : std_logic := '0';
    signal w_x, w_thr, w_low, w_g, w_cam, w_nc, w_fc : std_logic;

    -- what it hands out
    signal s_low  : unsigned(11 downto 0) := to_unsigned(512, 12);   -- the dark bound
    signal s_g    : unsigned(11 downto 0) := to_unsigned(364, 12);   -- gain x 256
    constant s_bc : unsigned(5 downto 0) := to_unsigned(50, 6);      -- the step of the smoothing, x 64: light
    constant s_ro : unsigned(12 downto 0) := to_unsigned(2048, 13);  -- how many rows further down the map is read, 2.11: 2 (1 / step - 1) + 1 / 2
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

    -- output
    signal s_ey   : unsigned(9 downto 0) := (others => '0');         -- the engine's light, 0 .. 1023
    signal s_eu, s_ev : signed(9 downto 0) := (others => '0');       -- its colour, Cb and Cr
    signal s_oy0, s_oy1, s_oy2, s_oyf : unsigned(9 downto 0) := (others => '0');
    signal s_ou0, s_ou1, s_ou2, s_ouf : signed(9 downto 0) := (others => '0');
    signal s_ov0, s_ov1, s_ov2, s_ovf : signed(9 downto 0) := (others => '0');
    signal s_out  : t_video_stream_yuv444_30b;

    ---------------------------------------------------------------------------
    -- ENGINE
    ---------------------------------------------------------------------------
    -- the line's own steps and the numbers from the processor's memory
    signal b_ad   : unsigned(5 downto 0);
    signal b_q    : std_logic_vector(15 downto 0) := (others => '0');
    signal n_c    : unsigned(2 downto 0) := (others => '0');         -- the clock in a turn of eight, 0 when pixel 0 is at t4
    signal n_run, n_end : std_logic := '0';                          -- from there to the clock when the last pixel is at C_P - 3
    signal l_on, l_1, l_ao, l_bo, l_x : std_logic := '0';
    signal l_q, l_a, l_b : unsigned(5 downto 0) := (others => '0');
    signal n_u    : unsigned(19 downto 0) := (others => '0');        -- the place in the tile: column 6.14, row 5.16
    signal n_y    : unsigned(20 downto 0) := (others => '0');
    signal h_u, h_v, h_sc, h_ss : unsigned(15 downto 0) := (others => '0');   -- the dots' screen, 1 = 65536; its steps
    signal t_y    : unsigned(18 downto 0) := (others => '0');        -- letters, 5.14 points: rows 6 .. 31, columns 13 .. 31, the letter itself in 16 .. 31
    signal t_x    : unsigned(18 downto 0) := (others => '0');
    signal t_st   : unsigned(15 downto 0) := (others => '0');
    signal t_row  : unsigned(2 downto 0) := (others => '0');
    signal t_col  : unsigned(3 downto 0) := (others => '0');
    signal r_y    : unsigned(9 downto 0) := (others => '0');         -- the row of the fine noise, 8.2

    -- the tears: one read of the tile a clock
    signal n_p, n_pu, n_ua : unsigned(9 downto 0) := (others => '0');
    signal n_rv   : unsigned(4 downto 0) := (others => '0');
    signal n_re, n_ro : unsigned(3 downto 0) := (others => '0');
    signal n_ce   : unsigned(4 downto 0);
    signal n_rp, n_ro3, n_ro4, n_co3, n_co4 : std_logic := '0';
    signal n_f3, n_f4, n_f5 : unsigned(3 downto 0) := (others => '0');
    signal s_t00, s_t10, s_t01, s_t11 : std_logic_vector(7 downto 0) := (others => '0');
    signal n_a00, n_a10, n_a01, n_a11, n_b00, n_b01 : unsigned(7 downto 0) := (others => '0');
    signal n_d0, n_d1 : signed(8 downto 0) := (others => '0');
    signal n_dd   : signed(6 downto 0) := (others => '0');
    signal n_dn   : std_logic := '0';
    signal n_r0, n_r1, n_r07, n_r08 : unsigned(9 downto 0) := (others => '0');
    signal n_dr   : signed(10 downto 0) := (others => '0');
    signal n_pl, n_ph : signed(13 downto 0) := (others => '0');
    signal n_val, n_vq : unsigned(9 downto 0) := (others => '0');
    signal n_s    : unsigned(10 downto 0) := (others => '0');
    signal n_th   : unsigned(10 downto 0) := (others => '0');
    signal n_e    : signed(11 downto 0) := (others => '0');
    signal n_ds, n_ds1, n_ds2, n_ds3 : signed(7 downto 0) := (others => '0');
    signal n_e2, n_mr : signed(9 downto 0) := (others => '0');
    type t_aa is array (0 to 3) of signed(14 downto 0);
    type t_ad is array (0 to 3) of signed(11 downto 0);
    type t_am is array (0 to 3) of signed(12 downto 0);
    type t_md is array (0 to 3) of signed(9 downto 0);
    signal a_a    : t_aa := (others => (others => '0'));             -- how far each layer is above its level at this pixel, x 8 (1024 = 1)
    signal a_d    : t_ad := (others => (others => '0'));
    signal a_m    : t_am := (others => (others => '0'));             -- the highest of the layers so far, up and to the left: who throws the shadow. x 2
    signal a_md   : t_md := (others => (others => '0'));
    signal w_n    : unsigned(4 downto 0) := (others => '0');
    signal w_p    : unsigned(9 downto 0) := (others => '0');
    signal w_t    : unsigned(7 downto 0) := (others => '0');
    signal a_w    : signed(11 downto 0) := (others => '0');          -- the width of the white edge, x 8
    signal a_wd   : signed(8 downto 0) := (others => '0');
    signal a_x    : signed(9 downto 0) := (others => '0');           -- layer 2's finer value, x 8, for the wrinkles and the board
    signal a_xd   : signed(6 downto 0) := (others => '0');
    signal x_w    : unsigned(3 downto 0) := (others => '0');
    signal b_n    : unsigned(4 downto 0) := (others => '0');

    -- the ragged edge
    signal r_x    : unsigned(11 downto 0) := (others => '0');        -- half pixels of 1080 lines
    signal r_ch   : std_logic_vector(4 downto 0) := (others => '0');
    type t_r2x is array (1 to 6) of std_logic_vector(1 downto 0);
    signal r_fx   : t_r2x := (others => "00");
    signal s_fnq  : std_logic_vector(3 downto 0) := (others => '0');
    signal r_q2, r_t : unsigned(3 downto 0) := (others => '0');
    signal r_v, r_rr, r_l, r_l6 : unsigned(5 downto 0) := (others => '0');
    signal r_d    : signed(6 downto 0) := (others => '0');
    signal r_n    : unsigned(6 downto 0) := (others => '0');         -- 0 .. 120
    signal r_r    : signed(9 downto 0) := (others => '0');

    signal g_l, g_x : std_logic_vector(11 downto 0) := x"5A3";       -- a noise a pixel, the same in every field: a line's start, the pixel's
    signal g_3    : unsigned(2 downto 0) := (others => '0');

    -- weather and board
    signal s_a    : unsigned(6 downto 0) := (others => '0');
    signal s_rh, s_cv : unsigned(3 downto 0) := (others => '0');
    signal s_st   : unsigned(2 downto 0) := (others => '0');
    signal b_o    : std_logic := '0';                                -- the board's scratches
    signal b_h    : std_logic_vector(8 downto 0) := (others => '1');
    signal b_v    : unsigned(3 downto 0) := (others => '0');
    signal b_k    : unsigned(2 downto 0) := (others => '0');

    -- the map at the picture's stages
    signal s_mdq  : std_logic_vector(15 downto 0) := (others => '0');
    signal m_a    : unsigned(9 downto 0) := (others => '0');
    signal m_t    : signed(8 downto 0) := (others => '0');

    -- the prints
    signal h_fu, h_fv : unsigned(5 downto 0) := (others => '0');
    signal h_su, h_sv : unsigned(6 downto 0) := (others => '0');
    signal h_r2   : unsigned(7 downto 0) := (others => '0');
    signal h_r3   : unsigned(8 downto 0) := (others => '0');
    signal h_l0, h_l1, h_l2, h_lv : unsigned(2 downto 0) := (others => '0');
    signal t_lt   : unsigned(3 downto 0) := (others => '0');
    signal t_cr   : unsigned(4 downto 0);
    signal t_ev   : unsigned(4 downto 0);
    signal s_l0q, s_l1q : std_logic_vector(1 downto 0) := (others => '0');
    signal t_rv   : std_logic := '0';
    signal t_g0, t_g1 : unsigned(1 downto 0) := (others => '0');
    signal t_ch   : std_logic_vector(3 downto 1) := (others => '0');
    signal t_xo   : std_logic := '0';
    type t_f4 is array (1 to 5) of std_logic_vector(3 downto 0);
    signal t_fx   : t_f4 := (others => (others => '0'));
    signal t_c, t_rr, t_l, t_l5 : unsigned(5 downto 0) := (others => '0');
    signal t_d    : signed(6 downto 0) := (others => '0');
    signal t_v    : unsigned(9 downto 0) := (others => '0');
    signal t_lv   : unsigned(1 downto 0) := (others => '0');
    signal t_z    : signed(9 downto 0) := (others => '0');
    signal t_k0, t_k1, t_k2, t_dk : unsigned(4 downto 0) := (others => '0');   -- the type is darker where the picture is

    -- the inks
    signal i_f    : unsigned(11 downto 0) := (others => '0');
    signal i_up, i_dn : signed(9 downto 0) := (others => '0');
    type t_i3 is array (1 to 3) of std_logic_vector(7 downto 0);
    signal s_il3  : t_i3 := (others => (others => '1'));             -- the three levels, and how far beyond them the light has to go
    signal s_ih   : unsigned(7 downto 0) := to_unsigned(9, 8);
    signal i_v    : unsigned(1 downto 0) := (others => '0');
    signal i_r    : unsigned(10 downto 0) := (others => '0');
    signal i_back, i_ld, i_st : std_logic := '0';
    signal s_ikq, i_t : std_logic_vector(1 downto 0) := (others => '0');

    -- movement
    signal m_wa, m_ad : unsigned(9 downto 0) := (others => '0');
    signal m_wd, m_q  : std_logic_vector(11 downto 0) := (others => '0');
    signal m_ph, m_pq : unsigned(4 downto 0) := (others => '0');     -- the part of the next step down that is due: this field's, the last one's
    signal m_df   : signed(9 downto 0) := (others => '0');
    signal m_ac   : signed(10 downto 0) := (others => '0');
    signal m_we, m_dec : std_logic := '0';
    signal m_cp, m_nc, m_ab : unsigned(7 downto 0) := (others => '0');
    signal m_m    : unsigned(3 downto 0) := (others => '0');
    signal m_0, m_1 : unsigned(8 downto 0) := (others => '0');
    signal m_d    : signed(8 downto 0) := (others => '0');
    signal m_v    : unsigned(8 downto 0) := (others => '0');
    signal m_s    : unsigned(8 downto 0) := (others => '0');

    -- the pixel: which layer, how far above its level, what hangs there, what light falls on it
    type t_e4 is array (0 to 3) of signed(11 downto 0);
    signal e_1    : t_e4 := (others => (others => '0'));
    signal k_s2, k_s3 : unsigned(1 downto 0) := (others => '0');
    signal k_b2, k_b3, k_t2, k_t3, k_ph4, k_ph5, k_ph6 : std_logic := '0';
    signal e_2    : signed(11 downto 0) := (others => '0');
    signal e_m    : signed(9 downto 0) := (others => '0');
    signal q_e, q_sh : signed(11 downto 0) := (others => '0');
    signal b_lv   : unsigned(2 downto 0) := (others => '0');
    signal c_ix   : unsigned(4 downto 0) := (others => '0');
    signal d_p    : unsigned(7 downto 0) := (others => '0');
    signal d_s    : unsigned(6 downto 0) := (others => '0');
    signal d_c    : unsigned(4 downto 0) := (others => '0');
    signal d_1    : unsigned(8 downto 0) := (others => '0');
    signal d_2    : signed(6 downto 0) := (others => '0');
    signal d_f    : unsigned(8 downto 0) := (others => '0');
    signal d_9    : unsigned(4 downto 0) := (others => '0');
    signal s_coq, c_w : std_logic_vector(15 downto 0) := (others => '0');
    signal f_l    : unsigned(7 downto 0) := (others => '0');         -- the light factor, 128 = 1
    signal f_c    : unsigned(5 downto 0) := (others => '0');
    signal x_y    : unsigned(9 downto 0) := (others => '0');
    signal x_c, x_v : signed(9 downto 0) := (others => '0');
    signal x_1    : std_logic_vector(3 downto 0) := (others => '0');
    signal y_pl, y_ph : signed(14 downto 0) := (others => '0');
    signal y_s    : unsigned(10 downto 0) := (others => '0');
    signal c_pl, c_ph3 : signed(13 downto 0) := (others => '0');
    signal c_sm   : signed(10 downto 0) := (others => '0');
    signal c_cl   : signed(9 downto 0) := (others => '0');

    -- what the processor hands to it
    signal w_set, w_off, w_ih, w_i1, w_i2, w_i3 : std_logic;
    signal s_set  : unsigned(2 downto 0) := (others => '0');

    -- the own scene
    signal o_2    : unsigned(6 downto 0) := (others => '0');
    signal o_dx, o_dy : unsigned(5 downto 0) := (others => '0');
    signal o_sq   : unsigned(6 downto 0) := (others => '0');
    signal o_d2   : unsigned(7 downto 0) := (others => '0');
    signal o_bd   : unsigned(5 downto 0) := (others => '0');
    signal o_bv   : unsigned(7 downto 0) := (others => '0');
    signal o_w    : signed(10 downto 0) := (others => '0');
    signal o_e    : signed(8 downto 0) := (others => '0');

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
    --   B, right to left:  3 buffer -> step back    6, 7 less the dark bound, x gain    11 camera strength, toward s_hv    14 done
    -- The same circuit serves the way out in every cell: clock 4 the map between two rows (p_red), clock s_ws the slope along the line (p_walk).
    -- ENGINE: s_hv (12 bits, at q(11) of pass B) = its own scene's brightness for column s_cw of row s_mvr (s_cb0 has the column from q(0) to
    -- q(8), s_cw from q(9) to q(17)). A finished cell is in s_twd with its place in s_twa and a strobe s_twv, at q(15).
    ---------------------------------------------------------------------------
    s_cb0 <= c_g when q_a = '1' else (not c_g) + 80;
    x_p   <= shift_left(resize(x_ph, 19), 3) + x_pl;

    p_pas : process(clk)
        variable v_t, v_s, v_m : unsigned(11 downto 0);
        variable v_ld : std_logic;
        variable v_r  : signed(13 downto 0);
        variable v_w  : unsigned(11 downto 0);
        variable v_o  : unsigned(C_PB - 1 downto 0);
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
                    v_t := s_hv; v_s := s_w;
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
                x_b <= s_nc(5 downto 0) or (5 downto 0 => s_nc(6));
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
            s_twv <= '0';
            if q(14) = '1' then
                s_twa <= f_ma(s_mvr, s_cw);
                s_twd <= x_r;
                s_twv <= q_b;
            end if;

            -- ENGINE: into the map (this file's own: as it is)
            -- (camera noise must not reach it: a cell follows only what is two steps or more away, and stops one step short)
            t_wv  <= t_wv(2 downto 0) & s_twv;
            t_wd  <= f_s(s_twd(11 downto 12 - C_PB)) - f_s(s_sq1);                      -- (at t_wv(2): the new less the old)
            s_mwe <= '0';
            if t_wv(3) = '1' and t_wd /= 0 and t_wd /= 1 and t_wd /= -1 then
                s_mwe <= '1';
            end if;
            s_mwa <= s_twa;
            v_o   := (others => not t_wd(C_PB));
            v_o(0) := '1';
            s_mwd <= std_logic_vector(s_twd(11 downto 12 - C_PB) + v_o);                -- (+ 1 or - 1)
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

    c_ad(C_PMA - 1 downto 2) <= unsigned(c_ir(C_PMA - 1 downto 2));
    c_ad(1) <= c_ir(1) or (c_ir(11) and c_xr(1));
    c_ad(0) <= c_ir(0) or (c_ir(10) and c_xr(0));
    c_ra    <= "111" & b_ad when c_on = '0' else c_ad when c_ph(1) = '1' else c_pc;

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
                when 8      => c_in <= "000000" & std_logic_vector(s_cnt);
                when 9      => c_in <= std_logic_vector(c_qq);
                when 10     => c_in <= x"000" & '0' & s_il & s_vc;
                when 11     => c_in <= x"000" & "00" & s_slow & not s_slow;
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
                if w_off = '1' then                                             -- done: it rests until the next field
                    c_on <= '0';
                end if;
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
    w_set <= c_ow and c_ir(8) and c_ir(0);
    w_off <= c_ow and c_ir(7) and c_ir(4);
    w_cam <= c_ow and c_ir(7) and c_ir(3);
    w_nc  <= c_ow and c_ir(7) and c_ir(2);
    w_fc  <= c_ow and c_ir(7) and c_ir(1);
    w_ih  <= c_ow and c_ir(7) and c_ir(0);
    w_i1  <= c_ow and c_ir(6) and c_ir(0);
    w_i2  <= c_ow and c_ir(6) and c_ir(1);
    w_i3  <= c_ow and c_ir(6) and c_ir(2);

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if w_x   = '1' then c_xr  <= std_logic_vector(c_a(1 downto 0)); end if;
            if w_low = '1' then s_low <= unsigned(c_a(14 downto 3)); end if;
            if w_g   = '1' then s_g   <= unsigned(c_a(15 downto 4)); end if;
            if w_set = '1' then s_set <= unsigned(c_a(2 downto 0)); end if;
            if w_ih  = '1' then s_ih  <= unsigned(c_a(14 downto 7)); end if;
            if w_i1  = '1' then s_il3(1) <= std_logic_vector(c_a(14 downto 7)); end if;
            if w_i2  = '1' then s_il3(2) <= std_logic_vector(c_a(14 downto 7)); end if;
            if w_i3  = '1' then s_il3(3) <= std_logic_vector(c_a(14 downto 7)); end if;
            if w_cam = '1' then s_cam <= unsigned(c_a(15 downto 9)); end if;
            if w_nc  = '1' then s_nc  <= unsigned(c_a(15 downto 9)); end if;
            if w_fc  = '1' then s_fc  <= unsigned(c_a(12 downto 0)); end if;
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
    begin
        if rising_edge(clk) then
            if c_h = 0 then v_b := s_va; else v_b := s_vb; end if;
            s_adr <= f_ma(v_b, c_g);
            if s_twv = '1' then s_adr <= s_twa; end if;                         -- (what the cell just finished held before)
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
    -- ENGINE
    -- Numbers out of the processor's memory while it rests. In a line, a turn of eight clocks: the four levels, the width of the white edge, the
    -- step along the tile. After a line, eight turns: down the tile, back along the dots' screen, their step, down the letters, where the row
    -- of letters starts (two turns), along the tile, the letters' step. l_1: the first line of a field, right after the processor is done
    ---------------------------------------------------------------------------
    n_end <= p_av(C_P - 3) and not p_av(C_P - 4);
    l_x   <= l_1 when l_q(5 downto 3) = 0 else l_q(0) and (l_q(4) xor l_q(3)) and not l_q(5);
    b_ad  <= "000" & n_c(0) & n_c(2 downto 1) when l_on = '0' else
             "001" & t_row when l_q(5 downto 3) = 4 else
             "01" & l_q(5 downto 3) & l_x;

    p_line : process(clk)
        variable v_t  : std_logic_vector(0 to 7);
        variable v_ty, v_tx : unsigned(19 downto 0);
        variable v_go : std_logic;
    begin
        if rising_edge(clk) then
            b_q <= s_pmq;
            n_c <= n_c + 1;
            if g_go = '1' then
                n_c   <= "000";
                n_run <= '1';
            elsif n_end = '1' then
                n_run <= '0';
            end if;
            if n_end = '1' or w_off = '1' then
                l_on <= '1';
                l_q  <= (others => '0');
                l_1  <= w_off;
            elsif l_on = '1' then
                l_q <= l_q + 1;
                if l_q = 63 then l_on <= '0'; end if;
            end if;
            l_a <= l_q;  l_ao <= l_on;
            l_b <= l_a;  l_bo <= l_ao;                 -- (b_q holds what l_b asked for)
            v_t := (others => '0');
            if l_bo = '1' then
                v_t(to_integer(l_b(5 downto 3))) := '1';
            end if;
            v_go := '0';
            if l_b(2 downto 0) = 0 then v_go := '1'; end if;

            -- the tile: down (the first line: eight times an eighth of its start), along
            if w_off = '1' then
                n_y <= (others => '0');
            elsif v_t(0) = '1' and (l_1 = '1' or v_go = '1') then
                n_y <= n_y + unsigned(b_q);
            end if;
            if v_t(5) = '1' then
                n_u <= (others => '0');
            elsif v_t(6) = '1' or (n_run = '1' and n_c = 7) then
                n_u <= n_u + unsigned(b_q);
            end if;

            -- the dots' screen
            if v_t(1) = '1' or v_t(2) = '1' then
                if l_b(0) = '0' then
                    h_sc <= unsigned(b_q);
                else
                    h_ss <= unsigned(b_q);
                end if;
            end if;
            if w_off = '1' then
                h_u <= (others => '0');
                h_v <= (others => '0');
            elsif n_run = '1' or (v_t(2) = '1' and v_go = '1' and l_1 = '0') then
                h_u <= h_u + h_sc;
                h_v <= h_v + h_ss;
            end if;

            -- letters: down. A new sheet of paper begins five points above them
            v_ty := resize(t_y, 20) + unsigned(b_q);
            if w_off = '1' then
                t_y   <= "01101" & "10000000000000";
                t_row <= (others => '0');
            elsif v_t(3) = '1' and v_go = '1' and l_1 = '0' then
                t_y <= v_ty(18 downto 0);
                if v_ty(19) = '1' then
                    t_y(18 downto 14) <= "00110";
                end if;
                if t_y(18 downto 14) = 10 and v_ty(14) = '1' then
                    t_row <= t_row + 1;
                end if;
            end if;
            -- along
            if v_t(4) = '1' or v_t(7) = '1' then
                t_st <= unsigned(b_q);
            end if;
            v_tx := resize(t_x, 20) + t_st;
            if v_t(3) = '1' then
                t_x   <= (others => '0');
                t_col <= (others => '0');
            elsif n_run = '1' or v_t(5) = '1' then
                t_x <= v_tx(18 downto 0);
                if v_tx(19) = '1' then
                    t_x(18 downto 14) <= "01100";
                    t_col <= t_col + 1;
                end if;
            end if;

            -- the row of the fine noise, four pixels of 1080 lines a point: six a row of cells
            if v_t(7) = '1' then
                r_y <= k_fy(21 downto 12) + ('0' & k_fy(21 downto 13));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The tears. The tile is a smooth noise on 64 x 32 points; each layer has a quarter of it to itself. One read a clock, straight between four
    -- points out of four banks: the even one of two neighbours stays the left one in the sum, only the share turns round. In slot n_c = 2 k layer
    -- k at its size, in 2 k + 1 four times finer, pushed sideways by the first value. Clocks after the slot:
    --   1 place and push  2 addresses  3 RAM  4 registers  5 differences  6 two rows  7 down  8 products  9 n_val
    -- Then n_s = first + finer / 4, n_e = that less the layer's level, and every eight pixels a new slope for its straight line (a_a, a_d). The slope
    -- is taken to the new value from where the line is, so nothing adds up. The difference between the far and the near corner is the
    -- field's slope toward the shadow: a sixteenth of it is 7 pixels across and 9 down.
    ---------------------------------------------------------------------------
    n_ce <= n_ua(9 downto 5) + ("0000" & n_ua(4 downto 4));

    p_rtl : process(clk)
    begin
        if rising_edge(clk) then
            s_t00 <= C_R00(to_integer(n_re & n_ce));
            s_t10 <= C_R10(to_integer(n_re & n_ua(9 downto 5)));
            s_t01 <= C_R01(to_integer(n_ro & n_ce));
            s_t11 <= C_R11(to_integer(n_ro & n_ua(9 downto 5)));
        end if;
    end process;

    p_tear : process(clk)
        variable v_g : unsigned(5 downto 0);
        variable v_p : signed(13 downto 0);
        variable v_q : signed(16 downto 0);
        variable v_a, v_b : unsigned(5 downto 0);
        variable v_m : signed(11 downto 0);
        variable v_h : signed(9 downto 0);
        variable v_k : unsigned(1 downto 0);
        variable v_e : signed(11 downto 0);
        variable v_w : signed(6 downto 0);
        variable v_aw : signed(11 downto 0);
        variable v_ax : signed(9 downto 0);
    begin
        if rising_edge(clk) then
            -- 1
            if n_c(0) = '0' then
                n_p  <= n_u(19 downto 10);
                n_pu <= n_c(1) & "000000000";
                n_rv <= (n_y(20) xor n_c(2)) & n_y(19 downto 16);
            else
                n_p  <= n_u(17 downto 8);
                case n_c(2 downto 1) is
                    when "00"   => n_pu <= "0001" & n_val(9 downto 4);
                    when "01"   => n_pu <= "0111" & n_val(9 downto 4);
                    when "10"   => n_pu <= "1011" & n_val(9 downto 4);
                    when others => n_pu <= "0011" & n_val(9 downto 4);
                end case;
                n_rv <= (n_y(18) xor n_c(2)) & n_y(17 downto 14);
            end if;
            -- 2
            n_ua <= n_p + n_pu;
            n_re <= n_rv(4 downto 1) + ("000" & n_rv(0 downto 0));
            n_ro <= n_rv(4 downto 1);
            n_rp <= n_rv(0);
            -- 3, 4
            n_f3  <= n_ua(3 downto 0) xor (3 downto 0 => n_ua(4));
            n_f4  <= n_f3;
            n_co3 <= n_ua(4);
            n_co4 <= n_co3;
            n_ro3 <= n_rp;
            n_ro4 <= n_ro3;
            n_a00 <= unsigned(s_t00);
            n_a10 <= unsigned(s_t10);
            n_a01 <= unsigned(s_t01);
            n_a11 <= unsigned(s_t11);
            -- 5
            n_f5  <= n_f4;
            n_d0  <= f_s(n_a10) - f_s(n_a00);
            n_d1  <= f_s(n_a11) - f_s(n_a01);
            n_b00 <= n_a00;
            n_b01 <= n_a01;
            if n_ro4 = n_co4 then
                v_a := n_a11(7 downto 2);  v_b := n_a00(7 downto 2);
            else
                v_a := n_a01(7 downto 2);  v_b := n_a10(7 downto 2);
            end if;
            n_dd  <= f_s(v_a) - f_s(v_b);
            n_dn  <= n_ro4;                                                     -- (the near corner is in an odd row: the other way round)
            -- 6
            v_p   := resize(f_mul(n_d0, n_f5), 14) + signed(resize(n_b00 & "0000", 14));
            n_r0  <= unsigned(v_p(11 downto 2));
            v_p   := resize(f_mul(n_d1, n_f5), 14) + signed(resize(n_b01 & "0000", 14));
            n_r1  <= unsigned(v_p(11 downto 2));
            if n_dn = '1' then v_w := not n_dd; else v_w := n_dd; end if;
            if n_c(0) = '1' then                                                -- (5 clocks after an even slot)
                n_ds <= resize(v_w, 8);
            else
                n_ds <= n_ds + v_w;
            end if;
            -- 7
            n_dr  <= f_s(n_r1) - f_s(n_r0);
            n_r07 <= n_r0;
            -- 8
            if n_c(0) = '1' then
                v_g := n_y(15 downto 10) xor (5 downto 0 => n_y(16));
            else
                v_g := n_y(13 downto 8) xor (5 downto 0 => n_y(14));
            end if;
            n_pl  <= f_mul(n_dr, v_g(2 downto 0));
            n_ph  <= f_mul(n_dr, v_g(5 downto 3));
            n_r08 <= n_r07;
            -- 9
            v_q   := resize(n_pl, 17) + shift_left(resize(n_ph, 17), 3);
            n_val <= unsigned(signed(n_r08) + v_q(15 downto 6));
            n_vq  <= n_val;

            -- both sizes, the level, movement
            n_s  <= resize(n_vq, 11) + n_val(9 downto 2);
            if (n_c(2) xor n_c(1)) = '1' then
                n_th <= unsigned(b_q(10 downto 0)) + m_s;                       -- the two layers on top feel movement more
            else
                n_th <= unsigned(b_q(10 downto 0)) + m_s(8 downto 1);
            end if;
            n_e  <= f_s(n_s) - f_s(n_th);
            v_k  := not n_c(2) & n_c(1);
            v_m  := a_a(to_integer(v_k))(14 downto 3);
            v_e  := n_e - v_m;
            for k in 0 to 3 loop
                a_a(k) <= a_a(k) + resize(a_d(k), 15);
                if n_c(0) = '0' and v_k = k then
                    a_d(k) <= v_e;
                end if;
            end loop;

            -- the shadow's
            if n_c(0) = '1' then
                n_ds1 <= n_ds;
                n_ds2 <= n_ds1;
                n_ds3 <= n_ds2;
            end if;
            v_e  := n_e - resize(n_ds3, 12);
            n_e2 <= v_e(11 downto 2);
            if n_c(0) = '1' and (n_c = 5 or n_e2 > n_mr) then
                n_mr <= n_e2;
            end if;
            v_k  := n_c(2 downto 1) + 1;
            v_h  := n_mr - a_m(to_integer(v_k))(12 downto 3);
            for k in 0 to 3 loop
                a_m(k) <= a_m(k) + resize(a_md(k), 13);
                if n_c(0) = '0' and v_k = k then
                    a_md(k) <= v_h;
                end if;
            end loop;

            -- the white edge's width follows layer 1's finer value, the wrinkles layer 2's, the board layer 3's
            v_aw := a_w + resize(a_wd, 12);
            v_ax := a_x + resize(a_xd, 10);
            if n_c = 4 then
                w_n <= f_edge(n_val(9 downto 4));
            end if;
            if n_c = 5 then
                w_p    <= unsigned(resize(f_mul(f_s(w_n), unsigned(b_q(4 downto 0))), 10));
                w_t(3) <= b_q(5);
            end if;
            if n_c = 6 then
                w_t <= resize(w_p(9 downto 3), 8) + (w_t(3 downto 3) & "000");
            end if;
            if n_c = 7 then
                a_wd <= f_s(w_t) - v_aw(11 downto 3);
            end if;
            a_w <= v_aw;
            if n_c = 7 then
                a_xd <= f_s(n_vq(9 downto 4)) - v_ax(9 downto 3);
            end if;
            a_x <= v_ax;
            v_w := v_ax(9 downto 3) - 26;
            if v_w(6) = '1' then
                x_w <= "0000";
            elsif v_w(5 downto 4) /= "00" then
                x_w <= "1111";
            else
                x_w <= unsigned(v_w(3 downto 0));
            end if;
            if n_c = 3 then
                b_n <= n_val(9 downto 5);                                       -- (layer 1's coarse value: how long the board's scratches are)
            end if;

            if g_go = '1' then
                a_a  <= (others => (others => '0'));
                a_d  <= (others => (others => '0'));
                a_m  <= (others => (others => '0'));
                a_md <= (others => (others => '0'));
                a_w  <= (others => '0');
                a_wd <= (others => '0');
                a_x  <= (others => '0');
                a_xd <= (others => '0');
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Movement, a point for every second cell both ways (40 x 23): pass B compares the smoothed brightness with a slow copy of it. What is
    -- further away than a little lights the point, and that dies away in some 2.5 s. In the same cell clock the two rows at the line being
    -- drawn are read, straight between them, and smoothed along the line in the tears' turns of eight.
    ---------------------------------------------------------------------------
    p_rmv : process(clk)
    begin
        if rising_edge(clk) then
            if m_we = '1' then
                r_mv(to_integer(m_wa)) <= m_wd;
            end if;
            m_q <= r_mv(to_integer(m_ad));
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
        variable v_p, v_n : unsigned(4 downto 0);
        variable v_9  : unsigned(8 downto 0);
        variable v_a, v_v : signed(10 downto 0);
        variable v_s  : signed(9 downto 0);
    begin
        if rising_edge(clk) then
            v_c := s_cb0(6 downto 1);
            v_r := s_mvr(5 downto 1);
            if c_h(2) = '1' then
                v_c := c_g(6 downto 1);
                v_r := k_fy(21 downto 17);
                if c_h(0) = '1' then v_r := v_r + 1; end if;
            end if;
            if v_c(5) = '1' then v_ad := "11" & v_r & v_c(2 downto 0); else v_ad := v_r & v_c(4 downto 0); end if;
            m_ad <= v_ad;
            if c_h = 2 then
                m_cp <= unsigned(m_q(11 downto 4));
                m_m  <= unsigned(m_q(3 downto 0));
            end if;
            -- the copy goes an eighth of the way, the fractions spread over the fields
            m_d  <= f_s(x_r(11 downto 4)) - f_s(m_cp);
            v_t  := s_fc(0) & s_fc(1) & s_fc(2);
            v_x  := resize(m_d, 10) + signed("0000000" & v_t);
            m_nc <= unsigned(signed(m_cp) + v_x(9 downto 3));
            m_ab <= unsigned(m_d(7 downto 0)) xor (7 downto 0 => m_d(8));
            -- what is left goes down a step three times in 32 sixtieths of a second. On the way out the part of the next step that is due is taken
            -- off already (in 32nds), so that a hole heals without steps. What is read was written a field ago: it goes with that field's part
            if c_end = '1' and z_run = '1' and z_n(3) = '1' then                -- (after a field's last row, before the next one's first line)
                v_p   := s_fc(4 downto 0) + shift_left(s_fc(4 downto 0), 1);
                m_dec <= '0';
                if v_p < m_ph then m_dec <= '1'; end if;
                m_ph  <= v_p;
                m_pq  <= m_ph;
            end if;
            m_we <= '0';
            if q(8) = '1' then
                v_e := f_s(m_ab) - 5;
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
            end if;
            -- the way out
            v_n := not m_pq;
            case m_q(3 downto 0) is
                when "0000" | "1110" => v_9 := unsigned(m_q(3 downto 0)) & "00000";
                when "0001"          => v_9 := "000" & v_n & '0';               -- (the last step twice as fast, down to nothing)
                when others          => v_9 := unsigned(m_q(3 downto 0)) & v_n;
            end case;
            if c_h = 6 then m_0 <= v_9; end if;
            if c_h = 7 then m_1 <= v_9; end if;
            m_df <= f_s(m_1) - f_s(m_0);
            v_a  := (others => '0');                                            -- straight between the rows: a bit of the place a clock, in the next cell
            if k_fy(12 + to_integer(c_h(2 downto 0))) = '1' then v_a := resize(m_df, 11); end if;
            if c_h = 8 then
                m_ac <= (others => '0');
            elsif c_h <= 4 then
                m_ac <= shift_right(m_ac, 1) + v_a;
            end if;
            if c_h = 5 then
                v_v := resize(f_s(m_0), 11) + shift_right(m_ac, 1);
                m_v <= unsigned(v_v(8 downto 0));
            end if;
            if n_c = 1 then
                v_s := f_s(m_v) - f_s(m_s);
                m_s <= unsigned(signed(m_s) + v_s(9 downto 2));
            end if;
            if s_sw(1) = '0' then                                               -- S8
                m_s <= (others => '0');
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The ragged edge: a fine noise, 32 x 32 points, four pixels of 1080 lines apart. A new point's upper row is read on its first clock, the lower one
    -- on its second (at SD a point is two clocks long). Clocks after r_x: 1 RAM  2 register  3 upper row  4 between the rows (once, on the second clock)
    -- 5 the points left and right of the pixel  6 difference  7 r_n (at C_F - 1; r_x is that many pixels ahead)
    ---------------------------------------------------------------------------
    p_rfn : process(clk)
        variable v_r : unsigned(4 downto 0);
    begin
        if rising_edge(clk) then
            v_r := r_y(6 downto 2);
            if r_ch(0) = '0' then v_r := v_r + 1; end if;
            s_fnq <= C_RFN(to_integer(v_r & (r_x(7 downto 3) + 1)));
        end if;
    end process;

    p_rag : process(clk)
        variable v_x : unsigned(11 downto 0);
        variable v_v : signed(7 downto 0);
        variable v_n : signed(8 downto 0);
    begin
        if rising_edge(clk) then
            v_x := r_x + s_vstep;
            if g_go = '1' then
                v_x := (others => '0');
            end if;
            r_x  <= v_x;
            r_ch <= r_ch(3 downto 0) & (v_x(3) xor r_x(3));
            r_fx(1) <= std_logic_vector(r_x(2 downto 1));
            for k in 2 to 6 loop r_fx(k) <= r_fx(k - 1); end loop;
            r_q2 <= unsigned(s_fnq);
            if r_ch(2) = '1' then
                r_t <= r_q2;
            else
                v_v := resize(f_mul(f_s(r_q2) - f_s(r_t), r_y(1 downto 0)), 8) + f_s(r_t & "00");
                r_v <= unsigned(v_v(5 downto 0));
            end if;
            if r_ch(4) = '1' then
                r_l  <= r_rr;
                r_rr <= r_v;
            end if;
            r_d  <= f_s(r_rr) - f_s(r_l);
            r_l6 <= r_l;
            v_n  := resize(f_mul(r_d, unsigned(r_fx(6))), 9) + f_s(r_l6 & "00");
            r_n  <= unsigned(v_n(7 downto 1));

            -- the map for tears by tone
            m_t <= (others => '0');
            if s_sw(0) = '1' then                                               -- S7
                m_t <= signed((not m_a(9)) & std_logic_vector(m_a(8 downto 1)));
            end if;
            r_r <= f_s(r_n(6 downto 1)) + resize(m_t, 10);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The map, delayed: written with d_t (t8), m_a at C_F - 2
    ---------------------------------------------------------------------------
    p_rmd : process(clk)
    begin
        if rising_edge(clk) then
            r_md(to_integer(s_wp)) <= "0000" & std_logic_vector(d_t);
            s_mdq <= r_md(to_integer(s_wp - (C_F - 12)));
            m_a   <= unsigned(s_mdq(11 downto 2));
        end if;
    end process;
    s_ow <= m_a;                                                                -- its own scene, as the map has it (a few pixels to the left)

    ---------------------------------------------------------------------------
    -- Halftone: how far from the middle of its cell, both ways, squared, against the light of the map. h_u at C_F - 5, h_lv at C_F + 3
    ---------------------------------------------------------------------------
    p_half : process(clk)
    begin
        if rising_edge(clk) then
            h_fu <= h_u(14 downto 9) xor (5 downto 0 => not h_u(15));
            h_fv <= h_v(14 downto 9) xor (5 downto 0 => not h_v(15));
            h_su <= f_sq6(h_fu);
            h_sv <= f_sq6(h_fv);
            h_r2 <= resize(h_su, 8) + h_sv;
            h_r3 <= resize(h_r2, 9) + m_a(9 downto 2);
            if h_r3(8) = '1' then
                h_l0 <= "000";
            elsif h_r3(7 downto 5) /= "111" then
                h_l0 <= "111";
            else
                h_l0 <= not h_r3(4 downto 2);
            end if;
            h_l1 <= h_l0;
            h_l2 <= h_l1;
            h_lv <= h_l2;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Type. t_x is at C_F - 4. The point to the right of the pixel is read, of the letter's even and its odd row by turns above and below; between the
    -- rows first (t_c, at + 3), then between two points (t_v, + 6), cut at one half (t_lv, + 7)
    ---------------------------------------------------------------------------
    t_cr <= t_x(18 downto 14) + 1;
    t_ev <= t_y(18 downto 14) + 1;

    p_rlt : process(clk)
    begin
        if rising_edge(clk) then
            s_l0q <= C_RL0(to_integer(t_lt & t_ev(3 downto 1) & t_cr(3 downto 0)));
            s_l1q <= C_RL1(to_integer(t_lt & t_y(17 downto 15) & t_cr(3 downto 0)));
        end if;
    end process;

    p_type : process(clk)
        variable v_g : unsigned(3 downto 0);
        variable v_c : signed(7 downto 0);
        variable v_v : signed(11 downto 0);
        variable v_h : unsigned(3 downto 0);
    begin
        if rising_edge(clk) then
            v_h  := ('0' & t_row) + (t_row & '0');
            t_lt <= (t_col + (t_col(1 downto 0) & "00")) xor (v_h(0) & v_h(3 downto 1));
            -- + 1, + 2
            t_xo <= t_x(14);
            t_ch <= t_ch(2 downto 1) & (t_x(14) xor t_xo);
            t_rv <= t_cr(4);
            t_fx(1) <= std_logic_vector(t_x(13 downto 10));
            for k in 2 to 5 loop t_fx(k) <= t_fx(k - 1); end loop;
            t_g0 <= (others => '0');
            t_g1 <= (others => '0');
            if t_rv = '1' and t_ev(4) = '1' then t_g0 <= unsigned(s_l0q); end if;
            if t_rv = '1' and t_y(18) = '1' then t_g1 <= unsigned(s_l1q); end if;
            -- + 3
            v_g  := t_y(13 downto 10) xor (3 downto 0 => t_y(14));
            v_c  := resize(f_mul(f_s(t_g1) - f_s(t_g0), v_g), 8) + f_s(t_g0 & "0000");
            t_c  <= unsigned(v_c(5 downto 0));
            -- + 4
            t_rr <= t_c;
            if t_ch(3) = '1' then t_l <= t_rr; end if;
            -- + 5, + 6, + 7
            t_d  <= f_s(t_rr) - f_s(t_l);
            t_l5 <= t_l;
            v_v  := resize(f_mul(t_d, unsigned(t_fx(5))), 12) + f_s(t_l5 & "0000");
            t_v  <= unsigned(v_v(9 downto 0));
            if t_v(9 downto 6) < 5 then
                t_lv <= "00";
            elsif t_v(9 downto 6) = 5 then
                t_lv <= "01";
            elsif t_v(9 downto 6) = 6 then
                t_lv <= "10";
            else
                t_lv <= "11";
            end if;
            -- darker under a map below about one half: at C_F - 1, C_F .. C_F + 3
            t_z  <= to_signed(262, 10) - f_s(m_a(9 downto 1));
            if t_z(9) = '1' then
                t_k0 <= "00000";
            elsif t_z(8 downto 5) /= "0000" then
                t_k0 <= "11111";
            else
                t_k0 <= unsigned(t_z(4 downto 0));
            end if;
            t_k1 <= t_k0;
            t_k2 <= t_k1;
            t_dk <= t_k2;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Inks. The arriving light, smoothed a little along the line (t6), against three levels that lie in it as a quarter, a half and three quarters lie in
    -- the map. The map has the first word: a level counts as passed or not as the map says until the light is s_ih beyond it on the other side. So the
    -- edges of the four tones lie still where the picture is flat. A whole line of tones is kept; the picture shows the one above, 260 pixels
    -- further right, and turns back at the right edge.
    ---------------------------------------------------------------------------
    p_rik : process(clk)
    begin
        if rising_edge(clk) then
            r_ik(to_integer(s_x)) <= std_logic_vector(i_v);
            s_ikq <= r_ik(to_integer(i_r));
        end if;
    end process;

    p_ink : process(clk)
        variable v_d : signed(12 downto 0);
        variable v_x : signed(9 downto 0);
        variable v_m, v_i : std_logic_vector(1 to 3);
        variable v_l : std_logic;
        variable v_a : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            v_d  := resize(f_s(s5_y), 13) - resize(f_s(i_f(11 downto 2)), 13);
            i_f  <= unsigned(signed(i_f) + v_d(11 downto 0));
            i_up <= f_s('0' & i_f(11 downto 4)) + f_s(s_ih);
            i_dn <= f_s('0' & i_f(11 downto 4)) - f_s(s_ih);
            i_st <= '0';
            if s_x(10 downto 4) = 0 then i_st <= '1'; end if;                   -- (the smoothing starts from black)
            v_m := (d_t(11) or d_t(10)) & d_t(11) & (d_t(11) and d_t(10));
            for k in 1 to 3 loop
                if v_m(k) = '1' then v_x := i_up; else v_x := i_dn; end if;
                v_i(k) := v_m(k);
                if i_st = '0' then
                    v_i(k) := '0';
                    if v_x > f_s(unsigned(s_il3(k))) then v_i(k) := '1'; end if;
                end if;
            end loop;
            i_v <= v_i(2) & ((v_i(1) and not v_i(2)) or v_i(3));

            -- where the line of tones is read: by eights to 260 pixels before the line begins, then along with it, and back from its end
            v_l := '0';
            case s_vc is
                when "00"   => if i_r(8) = '0' then v_l := '1'; end if;
                when "01"   => if i_r(7 downto 3) < 21 then v_l := '1'; end if;
                when others => if i_r(7) = '0' then v_l := '1'; end if;
            end case;
            v_a := (others => i_back);
            v_a(0) := not i_ld;
            v_a(3) := i_back or i_ld;
            if n_run = '0' then
                i_r    <= to_unsigned(6, 11);                                   -- (even: on the way back it never meets the address that is written)
                i_back <= '0';
                i_ld   <= '1';
            else
                if i_ld = '1' or p_av(C_P - 4) = '1' then
                    i_r <= i_r + v_a;
                end if;
                if v_l = '0' then i_ld <= '0'; end if;
                if i_r(10 downto 1) = s_wm1(10 downto 1) then i_back <= '1'; end if;
            end if;
            i_t <= s_ikq;
            if s_ln = 0 then i_t <= "00"; end if;                               -- (no line above the first)
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The pixel. C_F + 1 four heights  + 2 the first above zero, its height, the shadow of those above it  + 3 less the white edge  + 4 what is seen: the
    -- place in the colours, and all light as sums of logarithms (64 = half)  + 6 their sum; the colour word; the live picture  + 7 light, colour,
    -- factor  + 8 products  + 9 sums  + 10 out
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_k  : unsigned(1 downto 0);
        variable v_b, v_w : std_logic;
        variable v_p  : unsigned(1 downto 0);
        variable v_s  : signed(11 downto 0);
        variable v_4  : unsigned(3 downto 0);
        variable v_7  : unsigned(6 downto 0);
        variable v_t  : signed(9 downto 0);
        variable v_f  : unsigned(5 downto 0);
        variable v_n  : unsigned(2 downto 0);
        variable v_m  : unsigned(6 downto 0);
        variable v_y  : unsigned(9 downto 0);
        variable v_yy : signed(18 downto 0);
        variable v_cc : signed(16 downto 0);
        variable v_u, v_v : signed(9 downto 0);
    begin
        if rising_edge(clk) then
            -- C_F + 1
            for k in 0 to 3 loop
                e_1(k) <= a_a(k)(14 downto 3) + resize(r_r, 12);
            end loop;
            -- C_F + 2
            v_b := '0';
            if e_1(0)(11) = '0' then
                v_k := "00";
            elsif e_1(1)(11) = '0' then
                v_k := "01";
            elsif e_1(2)(11) = '0' then
                v_k := "10";
            else
                v_k := "11";
                v_b := e_1(3)(11);
            end if;
            k_s2 <= v_k;
            k_b2 <= v_b;
            k_t2 <= not e_1(0)(11);
            e_2  <= e_1(to_integer(v_k));
            if v_b = '0' then v_k := v_k - 1; end if;
            e_m  <= a_m(to_integer(v_k))(12 downto 3);
            -- C_F + 3
            k_s3 <= k_s2;
            k_b3 <= k_b2;
            k_t3 <= k_t2;
            q_e  <= e_2 - f_s(unsigned(a_w(10 downto 3)));
            q_sh <= (e_m & "00") + resize(r_r, 12) + 20;
            v_7  := (('0' & unsigned(a_x(8 downto 3))) + r_n(6 downto 2)) + ("1101" & g_3);
            b_lv <= v_7(5 downto 3) xor (2 downto 0 => v_7(6));                 -- (folded back at both ends)
            -- C_F + 4
            v_w := q_e(11) and not k_b3;
            v_p := k_s3 xor (1 downto 0 => s_sw(3));                            -- S10: the pile the other way up
            k_ph4 <= '0';
            c_ix  <= "011" & g_3(2 downto 1);
            d_p   <= to_unsigned(61, 8);
            if v_w = '1' then
                v_4 := unsigned(q_e(5 downto 2));                               -- darker toward the print
                if q_e(10 downto 6) /= "11111" then v_4 := "0000"; end if;
                d_p <= to_unsigned(56, 8) + v_4 + (('0' & not r_n(6 downto 4)) + g_3);
            elsif k_b3 = '1' then
                c_ix <= "10" & b_lv;
                d_p  <= "001" & (not b_k) & g_3(1 downto 0);
            else
                case v_p is
                    when "00"   => k_ph4 <= '1'; d_p <= to_unsigned(25, 8);
                    when "01"   => c_ix <= "11" & h_lv;
                    when "10"   => c_ix <= "00" & t_row(0) & t_lv; d_p <= to_unsigned(61, 8) + (t_dk & '0') + t_dk(4 downto 2);
                    when others => c_ix <= "010" & unsigned(i_t);
                end case;
            end if;
            if k_t3 = '1' or q_sh(11) = '1' then
                d_s <= (others => '0');
            elsif q_sh(10 downto 6) /= "00000" then
                d_s <= to_unsigned(94, 7);
            else
                d_s <= resize(unsigned(q_sh(5 downto 0)), 7) + unsigned(q_sh(5 downto 1));
            end if;
            v_4 := (others => '0');
            if k_b3 = '0' and q_e(11 downto 6) = "000000" then
                v_4 := not unsigned(q_e(5 downto 2));
            end if;
            d_c <= ('0' & v_4) + v_4(3 downto 1);
            -- C_F + 5
            k_ph5 <= k_ph4;
            d_1   <= resize(d_p, 9) + d_s;
            d_2   <= resize(f_s(d_9), 7) + resize(f_s(not x_w), 7) - resize(f_s(d_c), 7);
            -- C_F + 6
            k_ph6 <= k_ph5;
            d_f   <= unsigned(signed(d_1) + resize(d_2, 9));
            c_w   <= s_coq;
            -- C_F + 7: light x .875 for the picture, or out of the table; the factor
            if k_ph6 = '1' then
                v_4 := l_y(9 downto 6) - 1;
                v_y := v_4 & l_y(5 downto 0);
                if l_y(9 downto 6) = 0 then
                    v_y := (others => '0');
                end if;
                x_y <= v_y - v_y(9 downto 3);
            else
                x_y <= unsigned(c_w(15 downto 10)) & "0000";
            end if;
            v_m := '1' & not d_f(5 downto 0);
            case d_f(8 downto 6) is
                when "000"  => f_l <= v_m & '0';
                when "001"  => f_l <= '0' & v_m;
                when "010"  => f_l <= "00" & v_m(6 downto 1);
                when "011"  => f_l <= "000" & v_m(6 downto 2);
                when others => f_l <= "0000" & v_m(6 downto 3);
            end case;
            -- colour: Cb on the first pixel of a pair, Cr on the second, with the first one's factor
            x_1 <= x_1(2 downto 0) & l2_x;                                      -- x_1(0) at C_P
            if x_1(0) = '1' then
                if k_ph6 = '1' then
                    v_t := l_u & '0';
                    x_v <= l_v & '0';
                else
                    v_t := signed(c_w(9 downto 5)) & "00000";
                    x_v <= signed(c_w(4 downto 0)) & "00000";
                end if;
            else
                v_t := x_v;
            end if;
            v_n := s_st and (2 downto 0 => (k_ph6 and l_y(9)) or (not k_ph6 and c_w(15)));
            if x_1(0) = '1' then
                x_c <= v_t - signed("00000" & v_n & "00");                      -- the runs are brown
            else
                x_c <= v_t + signed("000000" & v_n & '0');
            end if;
            -- C_F + 8
            y_pl <= f_mul(f_s(x_y), f_l(3 downto 0));
            y_ph <= f_mul(f_s(x_y), f_l(7 downto 4));
            if x_1(1) = '1' then
                v_f := f_l(7 downto 2);
            else
                v_f := f_c;
            end if;
            f_c   <= v_f;
            c_pl  <= resize(f_mul(x_c, v_f(2 downto 0)), 14);
            c_ph3 <= resize(f_mul(x_c, v_f(5 downto 3)), 14);
            -- C_F + 9
            v_yy := resize(y_pl, 19) + shift_left(resize(y_ph, 19), 4);
            y_s  <= unsigned(v_yy(17 downto 7));
            v_cc := resize(c_pl, 17) + shift_left(resize(c_ph3, 17), 3);
            c_sm <= v_cc(15 downto 5);
            -- C_E
            if y_s(10) = '1' then
                s_ey <= (others => '1');
            else
                s_ey <= y_s(9 downto 0);
            end if;
            if c_sm > 440 then
                v_u := to_signed(440, 10);
            elsif c_sm < -440 then
                v_u := to_signed(-440, 10);
            else
                v_u := c_sm(9 downto 0);
            end if;
            c_cl <= v_u;
            if x_1(3) = '0' then                                                -- (Cb has come a clock before)
                s_eu <= c_cl;
                s_ev <= v_u;
            end if;
        end if;
    end process;

    p_rco : process(clk)
    begin
        if rising_edge(clk) then
            s_coq <= C_RCO(to_integer(s_set & c_ix));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- A noise a pixel: a shift register that starts every line from another number, the same ones in every field. S9: brown runs down the paper where a
    -- column's number and layer 3's slow noise are high. Scratches along the board, the same way
    ---------------------------------------------------------------------------
    p_wea : process(clk)
        variable v_d : signed(7 downto 0);
        variable v_s : signed(6 downto 0);
        variable v_k : unsigned(5 downto 0);
        variable v_4 : unsigned(3 downto 0);
        variable v_b : signed(4 downto 0);
    begin
        if rising_edge(clk) then
            if w_off = '1' then
                g_l <= x"5A3";
            elsif n_end = '1' then
                g_l <= g_l(10 downto 0) & (g_l(11) xor g_l(5) xor g_l(3) xor g_l(0));
            end if;
            if n_run = '0' then
                g_x <= g_l(7) & g_l(2) & g_l(9) & g_l(4) & g_l(11) & g_l(6) & g_l(1) & g_l(8) & g_l(3) & g_l(10) & g_l(5) & g_l(0);
            else
                g_x <= g_x(10 downto 0) & (g_x(11) xor g_x(10) xor g_x(9) xor g_x(3));
            end if;
            g_3 <= g_x(11) & g_x(6) & g_x(2);

            s_rh <= f_run(r_x(10 downto 6));
            v_d := f_s(s_rh & "000") - f_s(s_a);
            if n_c(1 downto 0) = 2 then
                s_a <= unsigned(signed(s_a) + v_d(7 downto 2));
            end if;
            if n_c = 7 then
                s_cv <= n_val(9 downto 6);
            end if;
            v_s := resize(f_s(s_a(6 downto 2)), 7) + resize(f_s(s_cv), 7) - 24;
            if v_s(6) = '1' or s_sw(2) = '0' then
                s_st <= "000";
            elsif v_s(5 downto 3) /= "000" then
                s_st <= "111";
            else
                s_st <= unsigned(v_s(2 downto 0));
            end if;
            d_9 <= (others => '0');
            if s_sw(2) = '1' then
                d_9 <= resize(s_st & '0', 5) + s_st + g_3(2 downto 0);
            end if;

            -- scratches on the board: a random number for every eighth pixel down, smoothed down, with layer 1's value along
            b_o <= r_y(4);
            if w_off = '1' then
                b_h <= "101100111";
            elsif r_y(4) /= b_o then
                b_h <= b_h(7 downto 0) & (b_h(8) xor b_h(4));
            end if;
            v_4 := b_h(8) & b_h(1) & b_h(5) & b_h(3);
            if s_vc /= "00" then
                v_4(0) := '0';                                                  -- (fewer lines: by twos)
            end if;
            v_b := f_s(v_4) - f_s(b_v);
            v_4 := (others => v_b(4));
            if v_b /= 0 then
                if s_vc = "00" then v_4(0) := '1'; else v_4(1 downto 0) := "10"; end if;
            end if;
            if w_off = '1' then
                b_v <= (others => '0');
            elsif n_end = '1' then
                b_v <= b_v + v_4;
            end if;
            v_k := resize(b_v, 6) + b_n;
            b_k <= "111";
            if v_k < 24 then
                b_k <= "000";
            elsif v_k < 32 then
                b_k <= v_k(2 downto 0);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Its own scene, for the camera at 0 %: soft discs that grow and shrink by turns, and a slanting band that travels and turns what it
    -- crosses inside out. One value a cell, s_hv, in q(8).
    ---------------------------------------------------------------------------
    p_own : process(clk)
        variable v_y : unsigned(5 downto 0);
        variable v_x : unsigned(6 downto 0);
        variable v_o : unsigned(6 downto 0);
        variable v_b : unsigned(5 downto 0);
        variable v_a : unsigned(9 downto 0);
        variable v_8 : unsigned(7 downto 0);
        variable v_s : std_logic;
    begin
        if rising_edge(clk) then
            -- the middles: a disc every 64 columns; 32 rows further down they stand between those above
            v_y := s_mvr + 24;
            v_s := v_y(5) xor v_y(4);
            v_x := s_cb0 + 8;
            v_x(5) := v_x(5) xor v_s;
            v_x(4 downto 0) := v_x(4 downto 0) xor (4 downto 0 => v_x(5));
            o_dx <= (v_x(3 downto 0) & "00") or (5 downto 0 => v_x(4));
            o_dy <= (v_y(3 downto 0) xor (3 downto 0 => v_y(4))) & "00";
            if q(1) = '1' then o_sq <= f_sq6(o_dx); else o_sq <= f_sq6(o_dy); end if;
            if q(2) = '1' then o_2 <= o_sq; end if;
            o_d2 <= resize(o_2, 8) + o_sq;
            v_o  := s_fc(8 downto 2) xor (6 downto 0 => s_fc(9) xor v_s);
            o_w  <= f_s('1' & v_o) - shift_left(resize(f_s(o_d2), 11), 1);
            -- the band: 64 columns apart, 1/32 of a column a step
            o_bd <= s_cb0(5 downto 0) + s_mvr + not s_fc(11 downto 6);
            v_a  := (o_bd(4 downto 0) & not s_fc(5 downto 1)) xor (9 downto 0 => not o_bd(5));
            v_8  := (others => '0');
            if v_a(9 downto 8) = "11" then
                v_8 := (v_a(6 downto 0) or (6 downto 0 => v_a(7))) & '1';
            end if;
            o_bv <= v_8;
            v_8  := unsigned(o_w(6 downto 0)) & '0';
            if o_w(10) = '1' or o_w(9 downto 4) = 0 then                        -- (neither quite black nor quite white)
                v_8 := x"20";
            elsif o_w(9 downto 7) /= "000" or o_w(6 downto 4) = "111" then
                v_8 := x"E0";
            end if;
            o_e  <= f_s(v_8) - f_s(o_bv);
            v_8  := unsigned(o_e(7 downto 0) xor (7 downto 0 => o_e(8)));
            if q(8) = '1' then
                s_hv <= v_8 & "0000";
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
