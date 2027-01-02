-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Vigil
-- Author:              czartroniks
--
-- One giant eye fills the screen and watches whatever moves in front of the camera. Lids, lashes and their mirror image in the wet eye,
-- 1,024 fibres in the iris, veins, a window in the cornea, and the room itself reflected in it, barrel shaped.
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it; F0 = t48, F(n) = t(48 + n), C_E = F16.
-- u = a pixel of a 1080-line picture (all shapes are in u); LU = 1/50 octave of light: everything inside the eye is a sum of LU.
--
--   p_tid     timing class from the timing ID          p_gavid  generated avid (parity-locked start, fixed-width end)
--   p_in      input latch (U / V swapped here), source, field start, counters
--   p_osc     the built-in picture for S11 = Osc: two travelling waves
--   p_ring    a ring in block RAM: the live picture and the syncs
--   p_cap, p_sum            128 x 60 cells of the camera picture (4 bits, kept while they stay near), sums for colour, light and movement
--   p_cor     polar coordinates of the iris, once every 16 pixels: 14 turns of a CORDIC, one a clock
--   p_look, p_mul, p_rad    what depends on them: the fibres' waves, the pupil's outline, light over the radius; one multiplier
--   p_run     straight lines between those points, for every pixel
--   p_fib     the fibres: four neighbours out of 4 x 1,024, blended             p_vein  veins, along the same waves
--   p_lid     both lids at 81 knots across, straight between them; shade under them
--   p_pai, p_wri, p_lin     lashes, painted a line at a time as strokes of a quarter pixel
--   p_room    the camera picture as the wet eye mirrors it                      p_win   the window
--   p_mix, p_skin           light to picture, skin (or the scene) around the eye, sum
--   p_rpm, p_cpu, p_reg     a tiny processor: gaze, lids, blinks, pupil, tables. Its program is in this file, in the lines that start
--                           with "--|"; the table below them is made from those lines
--   p_out     white 767, [1 2 1] on Y, U and V, blanking gate, U / V swapped back
--
-- Knots stand 24 u apart; 1.0 of the eye's own coordinates (qx, qy) is the iris's edge, 444 u.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture vigil of program_top is
    -- K2 has names: at program load the firmware writes the start name as its number (0 .. 5); a turned knob or a preset
    -- writes a 0 .. 1023 position. s_lbl2 = the position, or the middle of the named one's zone until a position has come.
    signal s_lbl2  : std_logic_vector(9 downto 0) := (others => '0');
    signal s_live2_n : std_logic := '0';

    constant C_E   : natural := 64;            -- the picture's last stage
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

    -- unsigned x unsigned
    function f_umul(a : unsigned; g : unsigned) return unsigned is
        variable p : signed(a'length + g'length downto 0);
    begin
        p := f_mul(f_s(a), g);
        return unsigned(p(a'length + g'length - 1 downto 0));
    end function;

    -- how many of four
    function f_pop4(v : std_logic_vector(3 downto 0)) return unsigned is
        type t_p is array (0 to 15) of unsigned(2 downto 0);
        constant r : t_p := ("000", "001", "001", "010", "001", "010", "010", "011", "001", "010", "010", "011", "010", "011", "011", "100");
    begin
        return r(to_integer(unsigned(v)));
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

    -- the first turns of the CORDIC as an angle, 16384 a turn: atan 1, 1/2, 1/4, 1/8 with their signs, less the middle of what is still to come
    function f_t4(s : std_logic_vector(3 downto 0)) return signed is
        type t_a is array (0 to 15) of integer;
        variable v : integer;
        variable r : signed(13 downto 0);
        type t_r is array (0 to 15) of signed(13 downto 0);
        variable t : t_r;
    begin
        for i in 0 to 15 loop
            v := -328;
            if (i / 8) mod 2 = 1 then v := v + 2048; else v := v - 2048; end if;
            if (i / 4) mod 2 = 1 then v := v + 1209; else v := v - 1209; end if;
            if (i / 2) mod 2 = 1 then v := v + 639;  else v := v - 639;  end if;
            if i mod 2 = 1       then v := v + 324;  else v := v - 324;  end if;
            t(i) := to_signed(v, 14);
        end loop;
        r := t(to_integer(unsigned(s)));
        return r;
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r16  is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_r16b is array (0 to 511)  of std_logic_vector(15 downto 0);
    type t_r8   is array (0 to 511)  of std_logic_vector(7 downto 0);
    type t_r4   is array (0 to 1023) of std_logic_vector(3 downto 0);
    type t_rm   is array (0 to 4095) of std_logic_vector(3 downto 0);
    constant C_PMA : natural := 10;                                                      -- the processor's memory: 2 ** C_PMA words
    type t_pm   is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);
    type t_p2   is array (0 to 255) of std_logic_vector(15 downto 0);                    -- and 256 more of program

    function f_hex(c : character) return std_logic_vector is
    begin
        if c <= '9' then
            return std_logic_vector(to_unsigned(character'pos(c) - 48, 4));
        end if;
        return std_logic_vector(to_unsigned(character'pos(c) - 55, 4));
    end function;

    function f_x4(s : string) return t_r4 is
        variable r : t_r4;
    begin
        for i in 0 to 1023 loop
            r(i) := f_hex(s(s'low + i));
        end loop;
        return r;
    end function;

    function f_x16(s : string) return t_r16 is
        variable r : t_r16;
    begin
        for i in 0 to 255 loop
            r(i) := f_hex(s(s'low + 4 * i)) & f_hex(s(s'low + 4 * i + 1)) & f_hex(s(s'low + 4 * i + 2)) & f_hex(s(s'low + 4 * i + 3));
        end loop;
        return r;
    end function;

    -- C_Fap: fibres, a = even / odd place round, p = even / odd row; C_W: waves 0 .. 127, the pupil's outline 128 .. 191 and how steep it
    -- lies 192 .. 255 (both written by the processor); C_RD: light over the radius; C_PR: skin; C_K: lids; C_LR: lashes
    -- [ tables
    constant C_F00 : t_r4 := f_x4(
        "7898879ABDCBCBBBBAB977963776343423010230021064421554566656634587766556886757645046457656655766776667" &
        "8889977541412244335553553421223451245767999886777675645215686520169ACCEFCB97300027A9CDDC962000024614" &
        "445566333247BCFFFFECBCCBBBA744689A9AEABAA9A98A778ABDDDEDDDCBCDCBA98A888B9BCBA74378BBBBCDDEDCCCCC99AB" &
        "9AB889B59B9CBBCACDA8BA9887434542456243268BDEFEEEDDECBCCCCB9BA98799BDCDDDCBBBABBCCDFFDEBBCCCB9ABACAAA" &
        "BAAA9DDDBA998AAA69779988A8675642322242144302399968999997A9789BBA9A87C5758B9A99ABDCDC9A77AADFFFFFDCDD" &
        "DECCCCBA99A99999A89BA8ACBBBA9BAC9CDCEECDBCCBA99989779AA988743223166787678BC9BAACCCADDCBCDD9888ACEEDB" &
        "DCA9AA8542444456733224002433579AABBBBAB988ABCACCBA974365557AECEEDCDABBDCECCCADDEFFFFDDA86877ACCDEFFE" &
        "DDCABABCAABCECDDA988989ACBBDEEDAADCBDBA8745687ABDFFECAAAA8ADDCBEA8BA9888ABBDBBABCBAB9989B98768988689" &
        "9A976A98AAA989B97985764322355676675865575646784577522566557687866875677668698BAEDDCDB9BDACCCBBBBCCCD" &
        "BBBAACBBCAEFFB95324235568789AC99BCAAABBBBA78ACAA898400049CCCDEFEDDDBAA79CDABCD646A4A88878459AA9999BA" &
        "BCCCCCDCAABBBA8B9B9BA9BA");
    constant C_F01 : t_r4 := f_x4(
        "CACAB9CCEFEEEEEDEBCBABB87AB89875443233334445345546566544545336AABA9BBBABBBAAAA8999BCBCCBCA7787787867" &
        "898898764365565542357666564421246755799ADDEEDCEFFCABCBC9BACC76786ACDBDFFFC9832027BCFFFFFEB977789BCAB" &
        "888765423667ACAFFEB79B78A9644379CDDDFDEDBAA99A899AACCBBAAABAABCB9689889A9CCDEAAA9CCDCCCCAABACCBBA997" &
        "AA86456447576654555656756666465444664559AB98ABBBBBDCCCDBBECDEBCBAADDDFFFDDEDCCCDEEDEECDCCCCBAAABCCDD" &
        "CEEEEDEDEDEDDDB9ABCCCAABCEFEDD9BBCDAA974576769AB9ABCA9A6ACCCCCC9BBBAB7978ABCCA89BDCDB99AABDEECEDC9AC" &
        "CBDEEDEEDDDCBBBBBAAAB9989ABBAB9A88ABAFEEBCBBA999B999BC99BAAAAB869CDCBBB9ABA9AAACABCBBBCCBA9BA9AABCAA" &
        "BDDEDCCBBCDCDDABA958BCACB757A78B99CDCBABA9ABAABDE977633468A78BBCCABAA9ABCA9AABBCCCBACCCA989ADDEDDEFD" &
        "CDBCCDECCDFDDCBDDAABABBBEBEEFFECEEECCDDA98779DBCFFDECB99AA8CCA9AB9A7746588AB99ADBDCCAB99AB868A625977" &
        "5899AAA8BBBAAABBAB9A9ABACBACADCACBCBACBBDCA9BBC7666887A9989ABBAADABBBCEDDBBDCABDEEEDDEDDDEBCBABCBACD" &
        "CBAABBCAABFFDA86667878BCADDC9AC965898AA9BA9BDAAABCC50000999BBCDCBCCBEDCAB99AB912699A94B69B788B679889" &
        "AA9AABBBA979686579979BCD");
    constant C_F10 : t_r4 := f_x4(
        "789787BACDBCBBBCBA9977755865534331101310030353312456566746554887665648886667553165566756556766776667" &
        "8889886423302344335444544322223531346759998876787655541534875400389BCDFDCA95000049AACCDB741000144253" &
        "455564331359BEFFFFDBBEBBBCA54578AA9BBCAA99B89977BCBDEEECEDBCDEBB9999B89AACBD853579BBBBDDDECDCCCB99CA" &
        "9B989A7998BCADBCBC9ABA987462235335413277ADEFEEEECEEBCCBBCAAA9B789CCBDECCBBBAABCCCDFDFDACCCCA9A9CBA9B" &
        "AA9ABDDCB9998AA77868A88A9776552232323134502258A869999988A7A89CA99A797665A9B9AAACCDDAA978AEDFFFFDDCDD" &
        "DDCCCBA999B7999A988BA8BBBBA9AC9B9DDDECDCBCBBA99A977AAAA877552152258886789DBABAADBACDCCBCEA8889BDDDCB" &
        "DCA9B974236445574521420134336899ACBBBAA8A8BBBBDCA9955446568CDCEDCCBCBBCDDCDBBDDFFFFFCB977588BCDEFFED" &
        "DCCAAABBABECCDDC888889ABBCCEEDD9BDCBDB9745666ABCFFFCBC988BBCDBBB99A9997ABBCCBBABCAAAB88AA87679886599" &
        "9A7A8A8BAA9B6AA9677674322265676765675567455676557741467557778885798487767768AACCDECCBACBCCCBDBBBCCCC" &
        "BBAACCABCBFFD95542234577779ABA9ACBACAACBB879BAAA79720016ABCDDFEDDDEB88BADBCAC954868989755479AA999ABA" &
        "DCBCCCDBBBBBA989AA99BAB9");
    constant C_F11 : t_r4 := f_x4(
        "BBC9A9BEEFEEFEDEDBBBAB979A999865432233344345255444565345454248BBB9ABBABBABBB99899ACCBCBBB87777878767" &
        "8988987534646654453767656543412576569A9CEEDEDCFFFBBCCB9BBBC966967CCCBFFFEA8721059BEFFFFFCA97789BBBAA" &
        "787764525668CACFFD97A9799753348BCECEEEECBA98AA89AAADCBBAAAA9BBBA76988999BDDEC9B9BCDDCCCBB8ACCBBA9979" &
        "A97746444477654555666765666556445575367ABA99BBBBBCDBCDCADDDCCBCB9CCCEFFDDDECCCCDEDDEDCBCCCBABABBCCDC" &
        "DEEEEDDDEDDDEDAAABCCBABDDEFDDAABBCB9A85466677AAA8BCC9B77CCCCBCB9BBBB98A7AABCB99ACDCC9AAAADDECDECA9AC" &
        "BCDEEDEDDECCCBBBAA9BA989ABABBA8989CCDDECCBBAA89AB8ABCA9AAAAA9887ACDBAC9AABB99BBCABBBABDBA9ABAAAADBAA" &
        "CDDECCCBCCCCEBAAA76ABBAB9B5A8797BADDCBABAA9AAACEC87742359988BACCCAABB9BBC9AABACDCBABCBBC88ABDEDCDEEE" &
        "BCCBCDDCCFFDBDCEBABABCDCBDDEFEDCDEDCCDC88978BCBDFECCCA8AA98AC99BBA877456B8BBB9BCDCBBAA9AAB678A339776" &
        "599AAA99BBABAABBA9A99BBBCABBBCBABCCBBBCCCBC9ABA676985AB9889BCBBAAACBCDDCBDCBAACEEEDDEDDDFEABBBBBCBDD" &
        "CAAABDAAECEFB977767869ABBEDA9BA8558B8A9AB9ADC9BBBD92000699ABBDECADBCDCC9999AB41399B838A49A76B867998A" &
        "ACA9BCBBA87697568C87DBCB");
    constant C_W : t_r16 := f_x16(
        "00E600E400DF00D600CB00BE00AF00A000910083007500690060005A00570057" &
        "005A005F0066006D0075007E008700900098009F00A500A900AC00AA009B0081" &
        "005C00310000FFCBFF96FF61FF30FF03FEDEFEC3FEB3FEB0FEBAFECFFEEDFF12" &
        "FF3CFF69FF98FFC6FFF2001A003C00560066006B0070007C008E00A500C000DC" &
        "00FA011901350150016701790185018A0185017401590136010D00E000B00080" &
        "005200270001FFE2FFCDFFC2FFC0FFB8FFAAFF97FF81FF68FF4EFF33FF19FF00" &
        "FEEAFED8FECBFEC4FEC4FED6FEF9FF29FF63FFA5FFEC0035007D00C100FF0132" &
        "015A017101770174016E01640159014B013C012D011E010F010200F700EE00E8" &
        "0306030603060306030603060306030603060306030603060306030603060306" &
        "0306030603060306030603060306030603060306030603060306030603060306" &
        "0306030603060306030603060306030603060306030603060306030603060306" &
        "0306030603060306030603060306030603060306030603060306030603060306" &
        "003F003F003F003F003F003F003F003F003F003F003F003F003F003F003F003F" &
        "003F003F003F003F003F003F003F003F003F003F003F003F003F003F003F003F" &
        "003F003F003F003F003F003F003F003F003F003F003F003F003F003F003F003F" &
        "003F003F003F003F003F003F003F003F003F003F003F003F003F003F003F003F");
    constant C_RD : t_r16 := f_x16(
        "0101010101010101010101010101010101010101010101010101010101010101" &
        "0101010101010101010101010101010101000100010000FF00FF00FE00FE00FD" &
        "00FD00FC00FC00FC00FC00FC00FC00FC00FD00FD00FE00FE00FF010001000101" &
        "01010101010101010100010000FF00FE00FD00FC00FA00F900F700F600F500F4" &
        "00F300F300F300F300F400F500F600F700F900FA00FC00FD00FE00FF01000100" &
        "0100010000FF00FD00FB00F900F600F300F000EC00E900E500E200DE00DB00D8" &
        "00D600D400D200D100D000CF00CE00CD00CC00CA00C800C600C300C000BC00B8" &
        "00B300AD00A700A0009900910088007F0076006C00630059004F0045003C0033" &
        "07EB0039004600460047004700480049004A004B004D004E004F005000520053" &
        "0055005600570059005A005B005D005E005F0060006100620063006400650066" &
        "006700670068006900690069006A006A006A006A006A006A006A006A006A006A" &
        "006A006A006A006A006A006A006A006A006A006A006A006A006A006A006A006A" &
        "07E207EA07F107F707FC07FF000200040005000500050004000207FF07FC07F9" &
        "07F607F407F107EE07EB07E807E507E307E007DD07DA07D707D507D207CF07CC" &
        "07C907C607C407C107BE07BB07B807B607B307B007AD07AA07A707A507A2079F" &
        "079C0799079707940791078E078B0788078607830780077D077A077807750772");
    constant C_PR : t_r16 := f_x16(
        "05000C012E023413371333032A1321021A0216011401140117021A111E022302" &
        "28032D13331338043C13401444034A0252125A025E115D01590152024C014702" &
        "42023F023DF13B02390238F23601350233F23202310130F22F012E022D0104F1" &
        "040004000400061108000A010C000E0110011202130114121501160216011612" &
        "160116021501150114121301130112011201110010010F010F000E110D010C00" &
        "0C010B000A000A01090009000901080008000801080008000801080008000800" &
        "0801080008100801080008000801080008000800080108000800080108000800" &
        "0801080008000800080108000800080108000800081008010800080008010800" &
        "0800080108000800080008010800080008010800080008000801080008000801" &
        "0800080008110800080008000801080008000801080008000801080008000800" &
        "62F475E575E674F56FE567E55CE54FF540E432F429F327F327F327F327F32AF3" &
        "2FF336F23D0243F34702470247F2470247F24602460246F24602460346F24602" &
        "46F24602460246F2460246F24602460246F24702480249024B024F0153025601" &
        "5801581153024B0142123A0334022F132B032713230220121C02190217121501" &
        "13011202110111011011100110010F010F020F01101110011001100110010F01" &
        "0E110E010D010C000C010B010A000A0009010900080008010800080008010800");
    constant C_K : t_r16 := f_x16(
        "593F637F6CBF757F7DBF857F8CBF937F99FF9FFFA5FFAB7FB07FB57FBA3FBEBF" &
        "C2BFC6BFCA7FCDFFD17FD47FD77FDA3EDCBEDF3DE17CE37CE57BE73AE8B9EA39" &
        "EB78EC77ED77EE36EEF5EF74EFF4F033F032F032EFF1EFB0EF2FEEAFEDEEED2D" &
        "EC2DEAECE9ABE82BE6AAE52AE329E128DF28DCE7DA66D7E6D525D265CF64CC24" &
        "C8E3C562C1A2BDA1B9A1B560B0E0AC1FA71FA1DE9C5E969D909D8A1C831C7BDB" &
        "F433EE2CE926E420E01ADC15D810D40CD109CE06CB04C803C502C302C001BE01" &
        "BC01BA01B801B701B501B301B201B101AF01AE01AD01AC01AB01AB01AA01A901" &
        "A901A801A802A702A702A702A702A702A702A703A703A703A703A703A804A804" &
        "631B6B1B729A79DA80D987598DD893D899989F57A497A9D6AED6B396B815BC95" &
        "C0D5C4D4C894CC54CF93D313D613D912DBD2DE52E091E2D1E511E6D0E890EA10" &
        "EB90EC8FED8FEE8FEF0FEF8EF00EF00EF00EEFCDEF8DEECDEE0DED0CEC0CEACC" &
        "E90CE78CE58BE38BE10BDE8BDC0BD90BD60AD28ACF0ACB4AC74AC30ABE8ABA09" &
        "B509AFC9AA49A4C99EC9988991C98B0983C97C4974886C4863C85AC851484788" &
        "A904A904AA04AB05AB05AC05AD05AE06AF07B108B209B30BB50DB70FB812BA15" &
        "BC18BE1CC020C324C528C82CCB31CE36D13CD442D849DC50E059E462E96CEE76" &
        "2B2B2A2928262422201E1C19171412100E0C0A08060504030201000000000000");
    constant C_LR : t_r16 := f_x16(
        "D6DA2DC616D28FD2ACD56FBA6FBE2CBAD0C6ABB5F4CBEFC60AB22DC273BA8EB9" &
        "8BAEEFAE2EAE4AA5699E0AB2EC9648A58999EBA12991A9A58A992A89CEA22999" &
        "E891488DE805EA8A898EF0850F89AD066E8D6B8688160D0DE91449112A81C901" &
        "4A190B15EB26A915B11D2E0EAC2D48110D296B144B1ACB2E081ECA22E9358C39" &
        "6E326E362B3D8D464B4511368E4E2F35CA41D3395041AE4FF456CD3EEB41AF43" &
        "1F001F002C9A1F001F001F000CAA1F0049A5C8921F001F000C8C1F006EA61F00" &
        "098D1F001F004D94EC051F0047891F0027891F001F00C8891F001F00288D6905" &
        "6C0A1F001F004A0A1F0008961F00A78987001F001F00CB891F00C8051F00C909" &
        "BEBD9EB51E4153D5DEDD9BAD3ED63AD574BD5AC1F8D6D6B8B7D2D5CAFEC1B299" &
        "B5B5509DF4C112AC12B9D1A49EB9F0B5F2B9B6B13CA96FB5FA8C8FB177A0519C" &
        "F395908C3098148816A1F814D99D0E199904AE1C34091084B105751D3201D210" &
        "F4057808BD09AE28971432240F204F243035CF08F3319A29B0153E29B73C7C2D" &
        "9035374591453E1CD2207445F525B7485E4E3E4DB35D5E51BD593C399E4A1E6A" &
        "1F0068121F00A70ACC211F00891D1F001F00A70928061F00CC811F00C8101F00" &
        "6C141F001F006B090C11A8151F00CA151F001F001F006E191F00E9151F001F00" &
        "1F001F001F001F001F001F001F001F001F001F001F001F001F001F001F001F00");
    -- ] tables

    signal r_f00 : t_r4   := C_F00;
    signal r_f01 : t_r4   := C_F01;
    signal r_f10 : t_r4   := C_F10;
    signal r_f11 : t_r4   := C_F11;
    signal r_w   : t_r16  := C_W;
    signal r_rd  : t_r16  := C_RD;
    signal r_pr  : t_r16  := C_PR;
    signal r_k   : t_r16  := C_K;
    signal r_lr  : t_r16  := C_LR;
    signal r_lv  : t_r16  := (others => (others => '0'));   -- the live picture and the syncs
    signal r_su  : t_r16  := (others => (others => '0'));   -- sums: light 0 .. 127, Cb 128, Cr 160, movement 192 and 208
    signal r_rme : t_rm   := (others => (others => '0'));   -- the room, even rows
    signal r_rmo : t_rm   := (others => (others => '0'));   -- odd rows
    signal r_rc  : t_r8   := (others => (others => '0'));   -- its colour, 32 x 15 cells
    signal r_ln  : t_r16b := (others => (others => '0'));   -- lashes on a line, four bits a pixel
    signal r_ty  : t_r16  := (others => (others => '0'));   -- light to luma, and to how much colour: iris, half, ruff, white, 64 steps each

    ---------------------------------------------------------------------------
    -- The processor's program and numbers (17-bit accumulator a, 16-bit words, four clocks an instruction):
    --   ld m, add m, sub m, st m;  mul m: a = a x m / 65536;  shr n;  ldn m: a = -1 - m;
    --   cn: a = max(a, 0);  cp: a = min(a, 0);  jmp, jn (a < 0), jp (a >= 0);  <name an input, >name an output
    --   (two bits of the instruction say which, a third number says bit 10 is set too);  name[x] the index's two bits on top;
    --   ld @name the address of name, which can be written into an instruction. It starts at 0; an interrupt goes to 1
    --
    --| .in k1 0
    --| .in k2 1
    --| .in k3 2
    --| .in k4 3
    --| .in k5 4
    --| .in k6 5
    --| .in ff 6                 ; < 0: a new field
    --| .in p12 7
    --| .in li 8                 ; of the sum asked for with >sa: the upper ten bits (light, or a colour with its sign)
    --| .in row 9                ; rows of cells that have come in, 0 .. 59
    --| .in cls 10               ; 0 = 1080 lines, 1 = 720, 2 = 576, 3 = 480; + 4 interlaced; + 8 with 24 .. 30 fields a second
    --| .in mv 11                ; the lower six bits: cells that moved
    --| .in s7 12                ; switches: < 0 = on
    --| .in s8 13
    --| .in s9 14
    --| .in s10 15
    --| .in a 16                 ; the accumulator itself
    --| .out x 8 4
    --| .out yk 8 3
    --| .out qx 8 2
    --| .out qy 8 1
    --| .out wx 8 0
    --| .out rti 7 3
    --| .out fd 7 2
    --| .out tk 7 1
    --| .out wr 7 0
    --| .out out 6 4
    --| .out ty 6 3
    --| .out col 7 4
    --| .out ta 5 4
    --| .out sa 5 3
    --| .out fc 5 2
    --| .out yp 5 1
    --| .out qsx 8 4 1
    --| .out hu 8 2 1
    --| .out hl 8 1 1
    --| .out hup 8 0 1
    --| .out hlp 7 4 1
    --| .out ilu 7 3 1
    --| .out vw 7 2 1
    --| .out k5s 7 1 1
    --| .out k6s 7 0 1
    --| .out so 5 4 1
    --| .out sq 5 3 1
    --|
    --| start:  jmp  loop
    --| ; ---- a line is over: hand out the next, work out the one after it
    --|         st   ia
    --|         ld   nqx
    --|         st   >qx
    --|         ld   nqy
    --|         st   >qy
    --|         ld   nyk
    --|         st   >yk
    --|         ld   nwx
    --|         st   >wx
    --|         ld   nwr
    --|         st   >wr
    --|         ld   nyk
    --|         add  dyk
    --|         st   nyk
    --|         sub  ywc                ; the window: from its middle, 1/16 u
    --|         st   it
    --|         shr  6                  ; it leans
    --|         add  wx0
    --|         st   nwx
    --|         ld   it
    --|         jp   i1
    --|         ldn  <a
    --| i1:     sub  c443               ; from the middle of a pane
    --|         jp   i2
    --|         ldn  <a
    --| i2:     sub  c392
    --|         ldn  <a
    --|         cn
    --|         sub  c32
    --|         cp
    --|         add  c32
    --|         st   nwr                ; 0 .. 32 = 0 .. 4 quarters of the line
    --|         ld   ypp                ; where the line lies in the iris
    --|         add  dyk
    --|         add  dyk
    --|         st   ypp
    --|         mul  c22943
    --|         add  q0y
    --|         st   nqy
    --|         ld   ia
    --|         st   >rti
    --| ; ---- one place of the light table: the list, moved by how light the material's colour is
    --| tab:    ld   tad
    --|         st   >ta
    --|         ld   tl
    --|         add  ofz
    --|         cn
    --|         add  ksho
    --|         st   n1
    --| n1:     ld   0
    --|         st   >ty
    --|         ld   tad
    --|         add  one
    --|         st   tad
    --|         ld   tl
    --|         add  one
    --|         st   tl
    --|         sub  c64
    --|         jn   loop
    --|         st   tl
    --|         ld   tad
    --|         sub  c256
    --|         jn   t1
    --|         st   tad
    --| t1:     ld   tad
    --|         shr  6
    --|         st   >x
    --|         ld   ofs[x]
    --|         st   ofz
    --|         jmp  loop
    --| ; ---- the pupil's edge out of the lists for cat and goat, between narrow and wide
    --| olist:  ld   u
    --|         add  kshp
    --|         st   n9
    --|         add  k7
    --|         st   n7
    --|         add  k8
    --|         st   n8
    --|         add  k10
    --|         st   n10
    --| n7:     ld   0                  ; how steep
    --|         st   s
    --|         ld   zero
    --| n8:     add  0                  ; wide
    --| n10:    sub  0                  ; less narrow
    --|         st   t
    --|         ld   m2
    --|         mul  t
    --| n9:     add  0
    --|         jmp  owr
    --| ; ---- the colours: two pairs, and how light each is
    --| cols:   st   n11
    --|         ld   c4
    --|         st   n
    --| n11:    ld   0
    --|         st   >col
    --|         ld   n11
    --|         add  one
    --|         st   n11
    --|         ld   n
    --|         sub  one
    --|         st   n
    --|         sub  one
    --|         jp   n11
    --|         ld   n11
    --|         st   n12
    --|         add  one
    --|         st   n13
    --| n12:    ld   0
    --|         add  blk
    --|         st   ofs
    --| n13:    ld   0
    --|         add  blk
    --|         st   ofs+2
    --|         jmp  field2
    --| .data
    --| .align 4
    --| ; by lines a picture: 1080, 720, 576, 480
    --| tdyk:   16, 24, 30, 36          ; a line, 1/16 u
    --| tx0:    15360, 15360, 11520, 11520      ; half the width, 1/16 u
    --| tqs:    16384, 24576, 32767, 32767
    --| ths:    32768, 21845, 16384, 16384
    --| til:    12083, 9062, 12083, 12083
    --| tll:    41260, 41260, 55017, 55017
    --| ofs:    -22, -14, -16, -8
    --| .align 2
    --| tbk:    207, 223
    --| pos:    17408, 19456            ; where the movement's middle has been held: across, up
    --| mid:    17408, 19456
    --| msm:    0, 0                    ; the movement's sums across, up
    --| dl:     0, 0
    --| kg:     65535, 25231
    --| kw:     14417, 4600
    --| rn:     12345, -20011
    --| tg:     0, 0
    --| fx:     0, 0
    --| gz:     0, 0
    --| csu:    0, 0
    --| csm:    0, 0
    --| ; ---- lists: narrow, how steep, wide
    --| cat:    113, 113, 115, 118, 122, 128, 135, 145, 159, 177, 201
    --|         236, 288, 372, 527, 854, 1270
    --|         63, 63, 62, 62, 61, 60, 58, 57, 55, 53, 51
    --|         48, 44, 38, 28, 20, 35
    --|         1024, 1027, 1036, 1051, 1073, 1101, 1136, 1179, 1228, 1284, 1346
    --|         1412, 1478, 1540, 1592, 1626, 1638
    --| goat:   942, 937, 841, 665, 525, 432, 368, 322, 289, 265, 246
    --|         232, 222, 214, 209, 206, 205
    --|         63, 61, 45, 40, 42, 43, 43, 45, 47, 50, 53
    --|         56, 58, 60, 62, 63, 63
    --|         1556, 1564, 1580, 1592, 1573, 1508, 1407, 1294, 1190, 1101, 1030
    --|         973, 930, 899, 877, 864, 860
    --| sho:    0, 4101, 4103, 5128, 5130, 6156, 6158, 7185, 8212, 9239, 10267
    --|         11294, 12323, 13352, 14381, 16435, 17466, 19521, 20553, 22610, 24667, 26726
    --|         28786, 30847, 32909, 35996, 38060, 40126, 42194, 44262, 46332, 49428, 51501
    --|         53574, 56674, 58749, 60826, 62903, 63956, 65009, 65049, 64078, 63105, 61103
    --|         59097, 56062, 53021, 48951, 44876, 41820, 37736, 34673, 30582, 27514, 24444
    --|         21373, 18302, 16254, 14206, 12158
    --| ; colours: iris Cb, Cr, ruff Cb, Cr, how light the iris, the ruff; the first is the scene's own
    --| pal:    0, 0, 0, 0, -9, -10
    --|         67, -51, 22, -23, -14, -15
    --|         -51, 38, -43, 17, -8, -9
    --|         -11, -49, -37, 3, -10, -11
    --|         8, -6, -2, 0, -6, -9
    --|         -42, 106, -57, 33, -19, -16
    --| ; ---- numbers
    --| zero:   0
    --| one:    1
    --| two:    2
    --| cmax:   32767
    --| m32k:   -32768
    --| kcat:   4096@cat                ; an instruction: add cat
    --| kgoat:  4096@goat
    --| k7:     -4079
    --| k8:     4113
    --| k10:    8158
    --| ksho:   @sho
    --| kpal:   @pal
    --| cso:    1024
    --| csq:    992
    --| c443:   443
    --| c392:   392
    --| c32:    32
    --| c22943: 22943
    --| c64:    64
    --| c256:   256
    --| c4:     4
    --| c130:   130
    --| c28:    28
    --| c160:   160
    --| c8:     8
    --| c16:    16
    --| c72:    72
    --| c7:     7
    --| c1966:  1966
    --| c24:    24
    --| c15728: 15728
    --| c28442: 28442
    --| c24576: 24576
    --| c19661: 19661
    --| c6226:  6226
    --| c30656: 30656
    --| c30720: 30720
    --| c3200:  3200
    --| c594:   594
    --| c11520: 11520
    --| c9600:  9600
    --| c56131: 56131
    --| m6600:  -6600
    --| c4000:  4000
    --| c48:    48
    --| m252:   -252
    --| c1638:  1638
    --| c1800:  1800
    --| c1801:  1801
    --| m456:   -456
    --| c360:   360
    --| c10:    10
    --| c328:   328
    --| c8190:  8190
    --| c17280: 17280
    --| c52429: 52429
    --| c5784:  5784
    --| c2446:  2446
    --| c39322: 39322
    --| c20710: 20710
    --| m22943: -22943
    --| c20000: 20000
    --| m57:    -57
    --| c146:   146
    --| c80:    80
    --| c96:    96
    --| c2:     2
    --| c128:   128
    --| c12:    12
    --| c16384: 16384
    --| c192:   192
    --| c63:    63
    --| c5120:  5120
    --| ; ---- what it remembers
    --| nqx:    0
    --| nqy:    0
    --| nyk:    0
    --| nwx:    0
    --| nwr:    0
    --| dyk:    16
    --| ywc:    0
    --| it:     0
    --| wx0:    0
    --| ypp:    0
    --| q0y:    0
    --| tad:    0
    --| tl:     0
    --| ofz:    0
    --| u:      0
    --| kshp:   0
    --| s:      0
    --| t:      0
    --| n:      0
    --| blk:    0
    --| nxt:    8
    --| nxc:    7
    --| b:      0
    --| v:      0
    --| w:      0
    --| l:      0
    --| m:      0
    --| dt:     0
    --| wa:     0
    --| mb:     0
    --| am:     0
    --| pt:     0
    --| tk:     0
    --| still:  0
    --| st1:    0
    --| tb:     120
    --| dz:     0
    --| tf:     0
    --| far:    0
    --| tw:     60
    --| bt:     1000
    --| bv:     0
    --| pl:     13762
    --| op:     0
    --| db:     0
    --| q:      0
    --| fc:     0
    --| k2h:    0
    --| k2i:    0
    --| k3h:    0
    --| kd:     0
    --| r:      0
    --| ia:     0
    --| m2:     0
    --| .code
    --| ; ---- between the fields' work: a new field has begun, an eighth of the picture is in, or nearly, or else the light table goes on
    --| loop:   ld   <ff
    --|         jn   s0                 ; (the last eighth)
    --|         ld   <row
    --|         sub  nxt
    --|         jp   s0
    --|         ld   <row
    --|         sub  nxc
    --|         jn   tab
    --| ; the colour of 8 places along the row
    --|         ld   c130
    --|         st   b
    --| s1:     ld   b
    --|         st   >sa
    --|         add  c4
    --|         st   b
    --|         ld   <li
    --|         add  csu
    --|         st   csu
    --|         ld   b
    --|         add  c28
    --|         st   >sa
    --|         ld   zero
    --|         ld   zero
    --|         ld   <li
    --|         add  csu+1
    --|         st   csu+1
    --|         ld   b
    --|         sub  c160
    --|         jn   s1
    --|         ld   nxc
    --|         add  c8
    --|         st   nxc
    --|         jmp  loop
    --| ; an eighth's movement: how many cells (u), and that times the column (v); its light (w)
    --| s0:     ld   nxt
    --|         shr  3
    --|         sub  one
    --|         st   >x
    --|         ld   tbk[b]
    --|         st   b
    --|         ld   zero
    --|         st   u
    --|         st   v
    --|         st   w
    --|         ld   c16
    --|         st   n
    --| s2:     ld   b
    --|         st   >sa
    --|         sub  one
    --|         st   b
    --|         ld   <li
    --|         add  w
    --|         st   w
    --|         ld   <mv
    --|         add  u
    --|         st   u
    --|         add  v
    --|         st   v
    --|         ld   n
    --|         sub  one
    --|         st   n
    --|         sub  one
    --|         jp   s2
    --|         ld   w
    --|         shr  1
    --|         add  l
    --|         st   l
    --|         ld   v
    --|         shr  2
    --|         add  msm
    --|         st   msm
    --|         ld   u
    --|         add  m
    --|         st   m
    --|         shr  1
    --|         add  msm+1
    --|         st   msm+1
    --|         ld   nxt
    --|         add  c8
    --|         st   nxt
    --|         sub  c72
    --|         jn   loop
    --|
    --| ; ==== a new field
    --|         st   >fd
    --|         ld   c7
    --|         st   nxc
    --|         add  one
    --|         st   nxt
    --|         ld   <cls
    --|         st   >x
    --|         ld   tdyk[x]
    --|         st   dyk
    --|         ld   <cls
    --|         jp   a1
    --|         ld   dyk
    --|         add  <a
    --|         st   dyk
    --|         ld   zero
    --| a1:     shr  2
    --|         add  one
    --|         st   dt                 ; sixtieths of a second
    --|         ld   rn                 ; chance
    --|         add  rn+1
    --|         add  l
    --|         st   t
    --|         ld   rn+1
    --|         st   rn
    --|         ld   t
    --|         st   rn+1
    --|         ld   <s9                ; wa < 0: it looks about by itself
    --|         jn   a2
    --|         ld   <k6
    --|         sub  cso
    --| a2:     st   wa
    --|         ld   m                  ; movement: 2048 = 512 cells
    --|         add  <a
    --|         add  <a
    --|         add  <a
    --|         st   mb
    --|         mul  <k6
    --|         sub  c1966
    --|         cp
    --|         add  c1966
    --|         st   am
    --|         sub  c24
    --|         jp   a3
    --|         ld   zero
    --|         jmp  a6
    --| a3:     ld   mb                 ; how far its middle lies from the place held so far, times its size
    --|         mul  pos
    --|         st   t
    --|         ld   msm
    --|         sub  t
    --|         st   dl
    --|         ld   mb
    --|         mul  pos+1
    --|         st   t
    --|         ld   msm+1
    --|         sub  t
    --|         st   dl+1
    --| a4:     ld   mb                 ; over the size, nearly: both doubled until it is 32768 .. 65535
    --|         jn   a5
    --|         add  <a
    --|         st   mb
    --|         ld   dl
    --|         add  <a
    --|         st   dl
    --|         ld   dl+1
    --|         add  <a
    --|         st   dl+1
    --|         jmp  a4
    --| a5:     ld   <k4                ; Nerves: how fast it follows
    --|         mul  c15728
    --|         add  c1966
    --|         st   t
    --|         mul  dl
    --|         st   dl
    --|         ld   t
    --|         mul  dl+1
    --|         jmp  a7
    --| a6:     st   dl
    --| a7:     st   dl+1
    --|         ld   <k6                ; the light: dark .81 open, bright .19
    --|         add  <a
    --|         mul  l
    --|         st   u
    --|         ld   tll[x]
    --|         mul  u
    --|         add  <a
    --|         st   t
    --|         ld   c28442
    --|         sub  t
    --|         sub  c24576
    --|         cp
    --|         add  c19661
    --|         cn
    --|         add  c6226
    --|         st   pt
    --|         ld   zero
    --|         st   l
    --|         st   m
    --|         st   msm
    --|         st   msm+1
    --|         ld   dt
    --|         st   tk
    --|
    --| ; ---- what happens in a sixtieth of a second. still = 64 for each without movement
    --| tick:   ld   am
    --|         sub  c130
    --|         jp   b2
    --|         ld   wa
    --|         jn   b3
    --|         ld   still
    --|         sub  c30656
    --|         cp
    --|         add  c30720
    --|         jmp  b4
    --| b2:     ld   still              ; it moves: suddenly, after a second of rest?
    --|         sub  c3200
    --|         jn   b3
    --|         ld   am
    --|         sub  c594
    --|         jn   b3
    --|         ld   cmax
    --|         st   st1
    --|         ld   zero
    --|         st   tb
    --| b3:     ld   zero
    --| b4:     st   still
    --|         sub  c11520             ; three seconds: it dozes off, in five more
    --|         cn
    --|         sub  dz
    --|         shr  3
    --|         add  dz
    --|         st   dz
    --|         ld   st1
    --|         sub  c256
    --|         cn
    --|         st   st1
    --| ; the gaze: a point is held, then the next one. Up and down first, then across
    --|         ld   tf
    --|         add  one
    --|         st   tf
    --|         ld   zero
    --|         st   far
    --|         ld   one
    --| g1:     st   n
    --|         st   >x
    --|         ld   pos[b]
    --|         add  dl[b]
    --|         st   pos[b]
    --|         ld   still              ; after a while of nothing it looks back at you
    --|         sub  c9600
    --|         jn   g2
    --|         ld   mid[b]
    --|         sub  pos[b]
    --|         shr  6
    --|         add  pos[b]
    --|         st   pos[b]
    --| g2:     ld   wa
    --|         jp   g3
    --|         ld   kw[b]
    --|         mul  rn[b]
    --|         jmp  g6
    --| g3:     ld   pos[b]
    --|         sub  mid[b]
    --|         st   t
    --|         jp   g4
    --|         ldn  <a
    --| g4:     st   u
    --|         ld   c56131             ; less and less further out
    --|         mul  u
    --|         st   v
    --|         ld   c28442
    --|         sub  v
    --|         st   v
    --|         ld   u
    --|         add  <a
    --|         mul  v
    --|         st   u
    --|         ld   kg[b]
    --|         mul  u
    --|         st   u
    --|         ld   t
    --|         jn   g5
    --|         ldn  u
    --|         jmp  g6
    --| g5:     ld   u
    --| g6:     st   tg[b]
    --|         ld   n
    --|         sub  one
    --|         jp   g7
    --|         ld   <s8                ; with the skin on, left and right as in a mirror
    --|         jp   g7
    --|         ldn  tg
    --|         st   tg
    --| g7:     ld   <s7                ; shy: the other way
    --|         jp   g8
    --|         ldn  tg[b]
    --|         st   tg[b]
    --| g8:     ld   tg[b]
    --|         sub  fx[b]
    --|         jp   g9
    --|         ldn  <a
    --| g9:     add  far
    --|         st   far
    --|         ld   n
    --|         sub  one
    --|         jp   g1
    --|         ld   wa
    --|         jn   g10
    --|         ld   <k4
    --|         mul  m6600
    --|         add  c4000
    --|         sub  far
    --|         jn   g11
    --| g10:    ld   tf
    --|         sub  tw
    --|         jn   g12
    --|         ld   far                ; (what chance adds to a jump keeps it from ever resting quite still)
    --|         sub  c48
    --|         jn   g12
    --| g11:    ld   zero
    --|         st   tf
    --|         ld   <k4
    --|         mul  m252
    --|         add  c160
    --|         st   tw
    --|         ld   <k4
    --|         mul  c1638
    --|         st   t
    --|         mul  rn
    --|         add  tg
    --|         st   fx
    --|         ld   t
    --|         shr  1
    --|         mul  rn+1
    --|         add  tg+1
    --|         st   fx+1
    --| g12:    ld   fx
    --|         sub  gz
    --|         shr  2
    --|         add  gz
    --|         st   gz
    --|         ld   fx+1
    --|         sub  gz+1
    --|         shr  2
    --|         add  gz+1
    --|         st   gz+1
    --| ; the blink: down in a sixth of a second, up more slowly
    --|         ld   bt
    --|         sub  c1800
    --|         cp
    --|         add  c1801
    --|         st   bt
    --|         ld   tb
    --|         sub  one
    --|         st   tb
    --|         jp   h1
    --|         ld   bt
    --|         sub  c48
    --|         jn   h1
    --|         ld   zero
    --|         st   bt
    --|         ld   <k4
    --|         mul  m456
    --|         add  c360
    --|         st   t
    --|         ld   rn
    --|         mul  t
    --|         st   tb
    --|         ld   t
    --|         shr  1
    --|         add  tb
    --|         st   tb
    --| h1:     ld   bt
    --|         sub  c10
    --|         jp   h2
    --|         ld   bv
    --|         add  c3200
    --|         jmp  h3
    --| h2:     ld   bv
    --|         shr  3
    --|         st   u
    --|         ld   bv
    --|         sub  u
    --|         sub  c328
    --|         cn
    --| h3:     st   bv
    --|         ld   pt                 ; the pupil follows the light
    --|         sub  pl
    --|         shr  5
    --|         add  pl
    --|         st   pl
    --|         ld   tk
    --|         sub  one
    --|         st   tk
    --|         sub  one
    --|         jp   tick
    --|
    --| ; ==== the scene's own colour, made strong: both parts doubled until their sizes add up to 8192 .. 16383, then over that sum, nearly
    --|         ld   csu
    --|         sub  csm
    --|         shr  4
    --|         add  csm
    --|         st   csm
    --|         st   u
    --|         ld   csu+1
    --|         sub  csm+1
    --|         shr  4
    --|         add  csm+1
    --|         st   csm+1
    --|         st   v
    --|         ld   zero
    --|         st   csu
    --|         st   csu+1
    --|         ld   c7
    --|         st   n
    --| k1:     ld   u
    --|         jp   k2
    --|         ldn  <a
    --| k2:     st   t
    --|         ld   v
    --|         jp   k3
    --|         ldn  <a
    --| k3:     add  t
    --|         st   t
    --|         sub  c8190
    --|         jp   k4
    --|         ld   u
    --|         add  <a
    --|         st   u
    --|         ld   v
    --|         add  <a
    --|         st   v
    --|         ld   n
    --|         sub  one
    --|         st   n
    --|         jp   k1
    --| k4:     ld   c24576
    --|         sub  t
    --|         st   t
    --|         mul  u
    --|         shr  5
    --|         st   pal
    --|         shr  1
    --|         sub  c10
    --|         st   pal+2
    --|         ld   t
    --|         mul  v
    --|         shr  5
    --|         st   pal+1
    --|         shr  1
    --|         add  c10
    --|         st   pal+3
    --|
    --| ; ==== how far open: 16384 = awake at 100 %
    --|         ld   <cls
    --|         st   >x
    --|         ld   dz
    --|         mul  c28442
    --|         st   t
    --|         ld   st1
    --|         mul  c11520
    --|         add  c17280
    --|         sub  t
    --|         st   u
    --|         ld   <p12
    --|         add  <a
    --|         mul  u
    --|         st   u
    --|         ld   <s7
    --|         jp   j1
    --|         ld   c52429
    --|         mul  u
    --|         st   u
    --| j1:     ld   u
    --|         sub  c19661
    --|         cp
    --|         add  c19661
    --|         st   u
    --|         add  <a
    --|         mul  bv
    --|         st   t
    --|         ld   u
    --|         sub  t
    --|         st   op
    --| ; the lids
    --|         mul  c5784
    --|         sub  c360
    --|         st   t
    --|         ld   c2446
    --|         mul  gz+1
    --|         sub  t
    --|         ldn  <a
    --|         st   >hu
    --|         st   t
    --|         ld   ths[x]
    --|         mul  t
    --|         st   >hup
    --|         ld   op
    --|         mul  c1801
    --|         add  c328
    --|         st   t
    --|         ld   cso
    --|         mul  gz+1
    --|         add  t
    --|         st   >hl
    --|         st   t
    --|         ld   ths[x]
    --|         mul  t
    --|         st   >hlp
    --| ; the lashes' length: they shrink as the lid falls, turn over and hang
    --|         ld   op
    --|         sub  c1638
    --|         cn
    --|         sub  c8190
    --|         cp
    --|         add  c8190
    --|         add  <a
    --|         add  <a
    --|         st   t
    --|         ld   c39322
    --|         mul  t
    --|         add  t
    --|         sub  c19661
    --|         st   u
    --|         jp   j2
    --|         ldn  <a
    --| j2:     st   db
    --|         ld   til[x]
    --|         st   w
    --|         shr  1                  ; (not shorter than the painter's numbers can say)
    --|         sub  db
    --|         cn
    --|         add  db
    --|         add  one
    --|         st   db
    --|         ld   c256
    --|         st   b
    --|         ld   zero
    --|         st   q
    --| j3:     ld   w                  ; 1 / length, a division
    --|         sub  db
    --|         jn   j4
    --|         st   w
    --|         ld   q
    --|         add  b
    --|         st   q
    --| j4:     ld   db
    --|         shr  1
    --|         st   db
    --|         ld   b
    --|         shr  1
    --|         st   b
    --|         sub  one
    --|         jp   j3
    --|         ld   u
    --|         jp   j5
    --|         ld   q
    --|         add  m32k               ; (this sign says: hanging)
    --|         jmp  j6
    --| j5:     ld   q
    --| j6:     st   >ilu
    --| ; where the iris lies, narrower as the ball turns; the window goes most of the way with it; the room's middle
    --|         ld   gz
    --|         jp   j7
    --|         ldn  <a
    --| j7:     mul  <a
    --|         add  <a
    --|         add  c22943
    --|         st   t
    --|         mul  tqs[x]
    --|         st   >qsx
    --|         ldn  t
    --|         st   t
    --|         ld   tx0[x]
    --|         add  gz
    --|         add  <a
    --|         mul  t
    --|         st   nqx
    --|         ld   gz+1
    --|         add  <a
    --|         add  c20710
    --|         mul  m22943
    --|         st   q0y
    --|         ld   c56131
    --|         mul  gz+1
    --|         sub  c1966
    --|         st   ywc
    --|         ld   c56131
    --|         mul  gz
    --|         sub  c1966
    --|         add  tx0[x]
    --|         shr  3
    --|         st   t
    --|         ld   c10
    --|         sub  t
    --|         st   wx0
    --|         ld   c1966
    --|         mul  gz
    --|         add  cso
    --|         st   >so
    --|         ld   c1638
    --|         mul  gz+1
    --|         add  csq
    --|         st   >sq
    --| ; the first line: two steps of the line's work, by hand
    --|         ld   dyk
    --|         sub  c17280
    --|         st   t
    --|         shr  1
    --|         sub  dyk
    --|         st   nyk
    --|         ld   t
    --|         add  c20000
    --|         sub  dyk
    --|         sub  dyk
    --|         st   ypp
    --|         st   >tk
    --|         ld   ths[x]
    --|         mul  t
    --|         add  <a
    --|         st   >yp
    --|         st   >tk
    --| ; the knobs' small numbers
    --|         ld   <k5
    --|         mul  m57
    --|         add  c146
    --|         st   t
    --|         ld   <k5
    --|         mul  t
    --|         add  c4
    --|         st   t
    --|         ld   <k6
    --|         add  <a
    --|         mul  t
    --|         st   >k5s
    --|         ld   <k6
    --|         mul  c80
    --|         st   >k6s
    --|         ld   zero
    --|         st   blk
    --|         ld   <k4
    --|         mul  <k4
    --|         mul  c96
    --|         add  c2
    --|         st   t
    --|         ld   <s10
    --|         jp   l1
    --|         ld   c4
    --|         st   blk
    --|         ld   zero
    --|         st   t
    --| l1:     ld   t
    --|         st   >vw
    --|         ld   fc
    --|         add  dt
    --|         st   fc
    --|         st   >fc
    --|         ld   <k2                ; 0 .. 5: six numbers each. (It takes four steps of the knob to change it)
    --|         sub  k2h
    --|         jp   l2
    --|         ldn  <a
    --| l2:     sub  c128
    --|         jn   l3
    --|         ld   <k2
    --|         st   k2h
    --|         mul  c12
    --|         st   k2i
    --| l3:     ld   k2i
    --|         add  <a
    --|         add  k2i
    --|         add  <a
    --|         add  kpal
    --|         jmp  cols
    --| ; the pupil: K1 moves it to either side of what the light says
    --| field2: ld   <k1
    --|         sub  c16384
    --|         jp   p1
    --|         add  c16384
    --|         add  <a
    --|         add  <a
    --|         mul  pl
    --|         jmp  p2
    --| p1:     add  <a
    --|         add  <a
    --|         st   t
    --|         ld   cmax
    --|         sub  pl
    --|         st   u
    --|         ld   t
    --|         mul  u
    --|         add  pl
    --| p2:     st   u
    --|         ld   st1
    --|         mul  c15728
    --|         add  u
    --|         sub  cmax
    --|         cp
    --|         add  cmax
    --|         add  <a
    --|         st   m2
    --|         ld   kcat
    --|         st   kshp
    --|         ld   <k3
    --|         sub  k3h
    --|         jp   l4
    --|         ldn  <a
    --| l4:     sub  c128
    --|         jn   l5
    --|         ld   <k3
    --|         st   k3h
    --|         shr  13
    --|         st   kd
    --| l5:     ld   kd
    --|         sub  two
    --|         jn   p3
    --|         ld   kgoat
    --|         st   kshp
    --| ; its edge, from the top down both sides: d = 0 .. 32
    --| p3:     ld   c48
    --|         st   w
    --|         st   b
    --|         ld   c16
    --|         st   u
    --|         ldn  zero
    --|         st   db
    --|         ld   zero
    --|         st   q
    --| o2:     ld   kd
    --|         sub  one
    --|         jn   o4
    --|         sub  two
    --|         jn   olist
    --|         ld   q                 ; star: five rays
    --|         jp   o3
    --|         ldn  <a
    --| o3:     ldn  <a
    --|         add  cmax
    --|         cn
    --|         st   t
    --|         mul  t
    --|         st   v
    --|         add  <a
    --|         mul  t
    --|         st   s
    --|         ld   v
    --|         add  <a
    --|         sub  s
    --|         add  <a
    --|         add  <a
    --|         st   v
    --|         ld   m2
    --|         mul  c594
    --|         add  c192
    --|         st   t
    --|         ld   v
    --|         mul  t
    --|         st   t
    --|         ld   m2
    --|         mul  c594
    --|         add  c256
    --|         add  t
    --|         st   r
    --|         ld   c48
    --|         jmp  o5
    --| o4:     ld   m2                 ; round
    --|         mul  cso
    --|         add  c328
    --|         st   r
    --|         ld   c63
    --| o5:     st   s
    --|         ld   r
    --| owr:    st   r
    --|         ld   w
    --|         add  c128
    --|         st   >ta
    --|         ld   r
    --|         st   >out
    --|         ld   w
    --|         add  c192
    --|         st   >ta
    --|         ld   s
    --|         st   >out
    --|         ld   b
    --|         add  c128
    --|         st   >ta
    --|         ld   r
    --|         st   >out
    --|         ld   b
    --|         add  c192
    --|         st   >ta
    --|         ld   s
    --|         st   >out
    --|         ld   b
    --|         sub  one
    --|         st   b
    --|         ld   w
    --|         add  one
    --|         st   w
    --|         sub  c64
    --|         jn   o6
    --|         st   w
    --| o6:     ld   q
    --|         add  c5120
    --|         st   q
    --|         ld   u
    --|         add  db
    --|         st   u
    --|         jp   o7
    --|         ld   one
    --|         st   u
    --|         st   db
    --| o7:     ld   b
    --|         sub  c16
    --|         jp   o2
    --|         jmp  loop
    --
    signal r_pm : t_pm := (
        -- <<< made from the lines above
        x"C1EF",  -- 000 start  jmp  loop
        x"81ED",  -- 001        st   ia
        x"01B9",  -- 002        ld   nqx
        x"8304",  -- 003        st   >qx
        x"01BA",  -- 004        ld   nqy
        x"8302",  -- 005        st   >qy
        x"01BB",  -- 006        ld   nyk
        x"8308",  -- 007        st   >yk
        x"01BC",  -- 008        ld   nwx
        x"8301",  -- 009        st   >wx
        x"01BD",  -- 010        ld   nwr
        x"8281",  -- 011        st   >wr
        x"01BB",  -- 012        ld   nyk
        x"11BE",  -- 013        add  dyk
        x"81BB",  -- 014        st   nyk
        x"31BF",  -- 015        sub  ywc                ; the window: from its middle, 1/16 u
        x"81C0",  -- 016        st   it
        x"500C",  -- 017        shr  6                  ; it leans
        x"11C1",  -- 018        add  wx0
        x"81BC",  -- 019        st   nwx
        x"01C0",  -- 020        ld   it
        x"E017",  -- 021        jp   i1
        x"2210",  -- 022        ldn  <a
        x"317E",  -- 023 i1     sub  c443               ; from the middle of a pane
        x"E01A",  -- 024        jp   i2
        x"2210",  -- 025        ldn  <a
        x"317F",  -- 026 i2     sub  c392
        x"2210",  -- 027        ldn  <a
        x"6000",  -- 028        cn
        x"3180",  -- 029        sub  c32
        x"7000",  -- 030        cp
        x"1180",  -- 031        add  c32
        x"81BD",  -- 032        st   nwr                ; 0 .. 32 = 0 .. 4 quarters of the line
        x"01C2",  -- 033        ld   ypp                ; where the line lies in the iris
        x"11BE",  -- 034        add  dyk
        x"11BE",  -- 035        add  dyk
        x"81C2",  -- 036        st   ypp
        x"4181",  -- 037        mul  c22943
        x"11C3",  -- 038        add  q0y
        x"81BA",  -- 039        st   nqy
        x"01ED",  -- 040        ld   ia
        x"8288",  -- 041        st   >rti
        x"01C4",  -- 042 tab    ld   tad
        x"8230",  -- 043        st   >ta
        x"01C5",  -- 044        ld   tl
        x"11C6",  -- 045        add  ofz
        x"6000",  -- 046        cn
        x"117A",  -- 047        add  ksho
        x"8031",  -- 048        st   n1
        x"0000",  -- 049 n1     ld   0
        x"8248",  -- 050        st   >ty
        x"01C4",  -- 051        ld   tad
        x"1171",  -- 052        add  one
        x"81C4",  -- 053        st   tad
        x"01C5",  -- 054        ld   tl
        x"1171",  -- 055        add  one
        x"81C5",  -- 056        st   tl
        x"3182",  -- 057        sub  c64
        x"D1EF",  -- 058        jn   loop
        x"81C5",  -- 059        st   tl
        x"01C4",  -- 060        ld   tad
        x"3183",  -- 061        sub  c256
        x"D040",  -- 062        jn   t1
        x"81C4",  -- 063        st   tad
        x"01C4",  -- 064 t1     ld   tad
        x"500C",  -- 065        shr  6
        x"8310",  -- 066        st   >x
        x"0C8C",  -- 067        ld   ofs[x]
        x"81C6",  -- 068        st   ofz
        x"C1EF",  -- 069        jmp  loop
        x"01C7",  -- 070 olist  ld   u
        x"11C8",  -- 071        add  kshp
        x"8057",  -- 072        st   n9
        x"1177",  -- 073        add  k7
        x"804F",  -- 074        st   n7
        x"1178",  -- 075        add  k8
        x"8052",  -- 076        st   n8
        x"1179",  -- 077        add  k10
        x"8053",  -- 078        st   n10
        x"0000",  -- 079 n7     ld   0                  ; how steep
        x"81C9",  -- 080        st   s
        x"0170",  -- 081        ld   zero
        x"1000",  -- 082 n8     add  0                  ; wide
        x"3000",  -- 083 n10    sub  0                  ; less narrow
        x"81CA",  -- 084        st   t
        x"01EE",  -- 085        ld   m2
        x"41CA",  -- 086        mul  t
        x"1000",  -- 087 n9     add  0
        x"C4CF",  -- 088        jmp  owr
        x"805C",  -- 089 cols   st   n11
        x"0184",  -- 090        ld   c4
        x"81CB",  -- 091        st   n
        x"0000",  -- 092 n11    ld   0
        x"8290",  -- 093        st   >col
        x"005C",  -- 094        ld   n11
        x"1171",  -- 095        add  one
        x"805C",  -- 096        st   n11
        x"01CB",  -- 097        ld   n
        x"3171",  -- 098        sub  one
        x"81CB",  -- 099        st   n
        x"3171",  -- 100        sub  one
        x"E05C",  -- 101        jp   n11
        x"005C",  -- 102        ld   n11
        x"806A",  -- 103        st   n12
        x"1171",  -- 104        add  one
        x"806D",  -- 105        st   n13
        x"0000",  -- 106 n12    ld   0
        x"11CC",  -- 107        add  blk
        x"808C",  -- 108        st   ofs
        x"0000",  -- 109 n13    ld   0
        x"11CC",  -- 110        add  blk
        x"808E",  -- 111        st   ofs+2
        x"C46F",  -- 112        jmp  field2
        x"0000",  -- 113
        x"0000",  -- 114
        x"0000",  -- 115
        x"0010",  -- 116 tdyk   16, 24, 30, 36
        x"0018",  -- 117        16, 24, 30, 36
        x"001E",  -- 118        16, 24, 30, 36
        x"0024",  -- 119        16, 24, 30, 36
        x"3C00",  -- 120 tx0    15360, 15360, 11520, 11520
        x"3C00",  -- 121        15360, 15360, 11520, 11520
        x"2D00",  -- 122        15360, 15360, 11520, 11520
        x"2D00",  -- 123        15360, 15360, 11520, 11520
        x"4000",  -- 124 tqs    16384, 24576, 32767, 32767
        x"6000",  -- 125        16384, 24576, 32767, 32767
        x"7FFF",  -- 126        16384, 24576, 32767, 32767
        x"7FFF",  -- 127        16384, 24576, 32767, 32767
        x"8000",  -- 128 ths    32768, 21845, 16384, 16384
        x"5555",  -- 129        32768, 21845, 16384, 16384
        x"4000",  -- 130        32768, 21845, 16384, 16384
        x"4000",  -- 131        32768, 21845, 16384, 16384
        x"2F33",  -- 132 til    12083, 9062, 12083, 12083
        x"2366",  -- 133        12083, 9062, 12083, 12083
        x"2F33",  -- 134        12083, 9062, 12083, 12083
        x"2F33",  -- 135        12083, 9062, 12083, 12083
        x"A12C",  -- 136 tll    41260, 41260, 55017, 55017
        x"A12C",  -- 137        41260, 41260, 55017, 55017
        x"D6E9",  -- 138        41260, 41260, 55017, 55017
        x"D6E9",  -- 139        41260, 41260, 55017, 55017
        x"FFEA",  -- 140 ofs    -22, -14, -16, -8
        x"FFF2",  -- 141        -22, -14, -16, -8
        x"FFF0",  -- 142        -22, -14, -16, -8
        x"FFF8",  -- 143        -22, -14, -16, -8
        x"00CF",  -- 144 tbk    207, 223
        x"00DF",  -- 145        207, 223
        x"4400",  -- 146 pos    17408, 19456
        x"4C00",  -- 147        17408, 19456
        x"4400",  -- 148 mid    17408, 19456
        x"4C00",  -- 149        17408, 19456
        x"0000",  -- 150 msm    0, 0
        x"0000",  -- 151        0, 0
        x"0000",  -- 152 dl     0, 0
        x"0000",  -- 153        0, 0
        x"FFFF",  -- 154 kg     65535, 25231
        x"628F",  -- 155        65535, 25231
        x"3851",  -- 156 kw     14417, 4600
        x"11F8",  -- 157        14417, 4600
        x"3039",  -- 158 rn     12345, -20011
        x"B1D5",  -- 159        12345, -20011
        x"0000",  -- 160 tg     0, 0
        x"0000",  -- 161        0, 0
        x"0000",  -- 162 fx     0, 0
        x"0000",  -- 163        0, 0
        x"0000",  -- 164 gz     0, 0
        x"0000",  -- 165        0, 0
        x"0000",  -- 166 csu    0, 0
        x"0000",  -- 167        0, 0
        x"0000",  -- 168 csm    0, 0
        x"0000",  -- 169        0, 0
        x"0071",  -- 170 cat    113, 113, 115, 118, 122, 128, 135, 145, 159, 177, 201
        x"0071",  -- 171        113, 113, 115, 118, 122, 128, 135, 145, 159, 177, 201
        x"0073",  -- 172        113, 113, 115, 118, 122, 128, 135, 145, 159, 177, 201
        x"0076",  -- 173        113, 113, 115, 118, 122, 128, 135, 145, 159, 177, 201
        x"007A",  -- 174        113, 113, 115, 118, 122, 128, 135, 145, 159, 177, 201
        x"0080",  -- 175        113, 113, 115, 118, 122, 128, 135, 145, 159, 177, 201
        x"0087",  -- 176        113, 113, 115, 118, 122, 128, 135, 145, 159, 177, 201
        x"0091",  -- 177        113, 113, 115, 118, 122, 128, 135, 145, 159, 177, 201
        x"009F",  -- 178        113, 113, 115, 118, 122, 128, 135, 145, 159, 177, 201
        x"00B1",  -- 179        113, 113, 115, 118, 122, 128, 135, 145, 159, 177, 201
        x"00C9",  -- 180        113, 113, 115, 118, 122, 128, 135, 145, 159, 177, 201
        x"00EC",  -- 181        236, 288, 372, 527, 854, 1270
        x"0120",  -- 182        236, 288, 372, 527, 854, 1270
        x"0174",  -- 183        236, 288, 372, 527, 854, 1270
        x"020F",  -- 184        236, 288, 372, 527, 854, 1270
        x"0356",  -- 185        236, 288, 372, 527, 854, 1270
        x"04F6",  -- 186        236, 288, 372, 527, 854, 1270
        x"003F",  -- 187        63, 63, 62, 62, 61, 60, 58, 57, 55, 53, 51
        x"003F",  -- 188        63, 63, 62, 62, 61, 60, 58, 57, 55, 53, 51
        x"003E",  -- 189        63, 63, 62, 62, 61, 60, 58, 57, 55, 53, 51
        x"003E",  -- 190        63, 63, 62, 62, 61, 60, 58, 57, 55, 53, 51
        x"003D",  -- 191        63, 63, 62, 62, 61, 60, 58, 57, 55, 53, 51
        x"003C",  -- 192        63, 63, 62, 62, 61, 60, 58, 57, 55, 53, 51
        x"003A",  -- 193        63, 63, 62, 62, 61, 60, 58, 57, 55, 53, 51
        x"0039",  -- 194        63, 63, 62, 62, 61, 60, 58, 57, 55, 53, 51
        x"0037",  -- 195        63, 63, 62, 62, 61, 60, 58, 57, 55, 53, 51
        x"0035",  -- 196        63, 63, 62, 62, 61, 60, 58, 57, 55, 53, 51
        x"0033",  -- 197        63, 63, 62, 62, 61, 60, 58, 57, 55, 53, 51
        x"0030",  -- 198        48, 44, 38, 28, 20, 35
        x"002C",  -- 199        48, 44, 38, 28, 20, 35
        x"0026",  -- 200        48, 44, 38, 28, 20, 35
        x"001C",  -- 201        48, 44, 38, 28, 20, 35
        x"0014",  -- 202        48, 44, 38, 28, 20, 35
        x"0023",  -- 203        48, 44, 38, 28, 20, 35
        x"0400",  -- 204        1024, 1027, 1036, 1051, 1073, 1101, 1136, 1179, 1228, 1284, 1346
        x"0403",  -- 205        1024, 1027, 1036, 1051, 1073, 1101, 1136, 1179, 1228, 1284, 1346
        x"040C",  -- 206        1024, 1027, 1036, 1051, 1073, 1101, 1136, 1179, 1228, 1284, 1346
        x"041B",  -- 207        1024, 1027, 1036, 1051, 1073, 1101, 1136, 1179, 1228, 1284, 1346
        x"0431",  -- 208        1024, 1027, 1036, 1051, 1073, 1101, 1136, 1179, 1228, 1284, 1346
        x"044D",  -- 209        1024, 1027, 1036, 1051, 1073, 1101, 1136, 1179, 1228, 1284, 1346
        x"0470",  -- 210        1024, 1027, 1036, 1051, 1073, 1101, 1136, 1179, 1228, 1284, 1346
        x"049B",  -- 211        1024, 1027, 1036, 1051, 1073, 1101, 1136, 1179, 1228, 1284, 1346
        x"04CC",  -- 212        1024, 1027, 1036, 1051, 1073, 1101, 1136, 1179, 1228, 1284, 1346
        x"0504",  -- 213        1024, 1027, 1036, 1051, 1073, 1101, 1136, 1179, 1228, 1284, 1346
        x"0542",  -- 214        1024, 1027, 1036, 1051, 1073, 1101, 1136, 1179, 1228, 1284, 1346
        x"0584",  -- 215        1412, 1478, 1540, 1592, 1626, 1638
        x"05C6",  -- 216        1412, 1478, 1540, 1592, 1626, 1638
        x"0604",  -- 217        1412, 1478, 1540, 1592, 1626, 1638
        x"0638",  -- 218        1412, 1478, 1540, 1592, 1626, 1638
        x"065A",  -- 219        1412, 1478, 1540, 1592, 1626, 1638
        x"0666",  -- 220        1412, 1478, 1540, 1592, 1626, 1638
        x"03AE",  -- 221 goat   942, 937, 841, 665, 525, 432, 368, 322, 289, 265, 246
        x"03A9",  -- 222        942, 937, 841, 665, 525, 432, 368, 322, 289, 265, 246
        x"0349",  -- 223        942, 937, 841, 665, 525, 432, 368, 322, 289, 265, 246
        x"0299",  -- 224        942, 937, 841, 665, 525, 432, 368, 322, 289, 265, 246
        x"020D",  -- 225        942, 937, 841, 665, 525, 432, 368, 322, 289, 265, 246
        x"01B0",  -- 226        942, 937, 841, 665, 525, 432, 368, 322, 289, 265, 246
        x"0170",  -- 227        942, 937, 841, 665, 525, 432, 368, 322, 289, 265, 246
        x"0142",  -- 228        942, 937, 841, 665, 525, 432, 368, 322, 289, 265, 246
        x"0121",  -- 229        942, 937, 841, 665, 525, 432, 368, 322, 289, 265, 246
        x"0109",  -- 230        942, 937, 841, 665, 525, 432, 368, 322, 289, 265, 246
        x"00F6",  -- 231        942, 937, 841, 665, 525, 432, 368, 322, 289, 265, 246
        x"00E8",  -- 232        232, 222, 214, 209, 206, 205
        x"00DE",  -- 233        232, 222, 214, 209, 206, 205
        x"00D6",  -- 234        232, 222, 214, 209, 206, 205
        x"00D1",  -- 235        232, 222, 214, 209, 206, 205
        x"00CE",  -- 236        232, 222, 214, 209, 206, 205
        x"00CD",  -- 237        232, 222, 214, 209, 206, 205
        x"003F",  -- 238        63, 61, 45, 40, 42, 43, 43, 45, 47, 50, 53
        x"003D",  -- 239        63, 61, 45, 40, 42, 43, 43, 45, 47, 50, 53
        x"002D",  -- 240        63, 61, 45, 40, 42, 43, 43, 45, 47, 50, 53
        x"0028",  -- 241        63, 61, 45, 40, 42, 43, 43, 45, 47, 50, 53
        x"002A",  -- 242        63, 61, 45, 40, 42, 43, 43, 45, 47, 50, 53
        x"002B",  -- 243        63, 61, 45, 40, 42, 43, 43, 45, 47, 50, 53
        x"002B",  -- 244        63, 61, 45, 40, 42, 43, 43, 45, 47, 50, 53
        x"002D",  -- 245        63, 61, 45, 40, 42, 43, 43, 45, 47, 50, 53
        x"002F",  -- 246        63, 61, 45, 40, 42, 43, 43, 45, 47, 50, 53
        x"0032",  -- 247        63, 61, 45, 40, 42, 43, 43, 45, 47, 50, 53
        x"0035",  -- 248        63, 61, 45, 40, 42, 43, 43, 45, 47, 50, 53
        x"0038",  -- 249        56, 58, 60, 62, 63, 63
        x"003A",  -- 250        56, 58, 60, 62, 63, 63
        x"003C",  -- 251        56, 58, 60, 62, 63, 63
        x"003E",  -- 252        56, 58, 60, 62, 63, 63
        x"003F",  -- 253        56, 58, 60, 62, 63, 63
        x"003F",  -- 254        56, 58, 60, 62, 63, 63
        x"0614",  -- 255        1556, 1564, 1580, 1592, 1573, 1508, 1407, 1294, 1190, 1101, 1030
        x"061C",  -- 256        1556, 1564, 1580, 1592, 1573, 1508, 1407, 1294, 1190, 1101, 1030
        x"062C",  -- 257        1556, 1564, 1580, 1592, 1573, 1508, 1407, 1294, 1190, 1101, 1030
        x"0638",  -- 258        1556, 1564, 1580, 1592, 1573, 1508, 1407, 1294, 1190, 1101, 1030
        x"0625",  -- 259        1556, 1564, 1580, 1592, 1573, 1508, 1407, 1294, 1190, 1101, 1030
        x"05E4",  -- 260        1556, 1564, 1580, 1592, 1573, 1508, 1407, 1294, 1190, 1101, 1030
        x"057F",  -- 261        1556, 1564, 1580, 1592, 1573, 1508, 1407, 1294, 1190, 1101, 1030
        x"050E",  -- 262        1556, 1564, 1580, 1592, 1573, 1508, 1407, 1294, 1190, 1101, 1030
        x"04A6",  -- 263        1556, 1564, 1580, 1592, 1573, 1508, 1407, 1294, 1190, 1101, 1030
        x"044D",  -- 264        1556, 1564, 1580, 1592, 1573, 1508, 1407, 1294, 1190, 1101, 1030
        x"0406",  -- 265        1556, 1564, 1580, 1592, 1573, 1508, 1407, 1294, 1190, 1101, 1030
        x"03CD",  -- 266        973, 930, 899, 877, 864, 860
        x"03A2",  -- 267        973, 930, 899, 877, 864, 860
        x"0383",  -- 268        973, 930, 899, 877, 864, 860
        x"036D",  -- 269        973, 930, 899, 877, 864, 860
        x"0360",  -- 270        973, 930, 899, 877, 864, 860
        x"035C",  -- 271        973, 930, 899, 877, 864, 860
        x"0000",  -- 272 sho    0, 4101, 4103, 5128, 5130, 6156, 6158, 7185, 8212, 9239, 10267
        x"1005",  -- 273        0, 4101, 4103, 5128, 5130, 6156, 6158, 7185, 8212, 9239, 10267
        x"1007",  -- 274        0, 4101, 4103, 5128, 5130, 6156, 6158, 7185, 8212, 9239, 10267
        x"1408",  -- 275        0, 4101, 4103, 5128, 5130, 6156, 6158, 7185, 8212, 9239, 10267
        x"140A",  -- 276        0, 4101, 4103, 5128, 5130, 6156, 6158, 7185, 8212, 9239, 10267
        x"180C",  -- 277        0, 4101, 4103, 5128, 5130, 6156, 6158, 7185, 8212, 9239, 10267
        x"180E",  -- 278        0, 4101, 4103, 5128, 5130, 6156, 6158, 7185, 8212, 9239, 10267
        x"1C11",  -- 279        0, 4101, 4103, 5128, 5130, 6156, 6158, 7185, 8212, 9239, 10267
        x"2014",  -- 280        0, 4101, 4103, 5128, 5130, 6156, 6158, 7185, 8212, 9239, 10267
        x"2417",  -- 281        0, 4101, 4103, 5128, 5130, 6156, 6158, 7185, 8212, 9239, 10267
        x"281B",  -- 282        0, 4101, 4103, 5128, 5130, 6156, 6158, 7185, 8212, 9239, 10267
        x"2C1E",  -- 283        11294, 12323, 13352, 14381, 16435, 17466, 19521, 20553, 22610, 24667, 26726
        x"3023",  -- 284        11294, 12323, 13352, 14381, 16435, 17466, 19521, 20553, 22610, 24667, 26726
        x"3428",  -- 285        11294, 12323, 13352, 14381, 16435, 17466, 19521, 20553, 22610, 24667, 26726
        x"382D",  -- 286        11294, 12323, 13352, 14381, 16435, 17466, 19521, 20553, 22610, 24667, 26726
        x"4033",  -- 287        11294, 12323, 13352, 14381, 16435, 17466, 19521, 20553, 22610, 24667, 26726
        x"443A",  -- 288        11294, 12323, 13352, 14381, 16435, 17466, 19521, 20553, 22610, 24667, 26726
        x"4C41",  -- 289        11294, 12323, 13352, 14381, 16435, 17466, 19521, 20553, 22610, 24667, 26726
        x"5049",  -- 290        11294, 12323, 13352, 14381, 16435, 17466, 19521, 20553, 22610, 24667, 26726
        x"5852",  -- 291        11294, 12323, 13352, 14381, 16435, 17466, 19521, 20553, 22610, 24667, 26726
        x"605B",  -- 292        11294, 12323, 13352, 14381, 16435, 17466, 19521, 20553, 22610, 24667, 26726
        x"6866",  -- 293        11294, 12323, 13352, 14381, 16435, 17466, 19521, 20553, 22610, 24667, 26726
        x"7072",  -- 294        28786, 30847, 32909, 35996, 38060, 40126, 42194, 44262, 46332, 49428, 51501
        x"787F",  -- 295        28786, 30847, 32909, 35996, 38060, 40126, 42194, 44262, 46332, 49428, 51501
        x"808D",  -- 296        28786, 30847, 32909, 35996, 38060, 40126, 42194, 44262, 46332, 49428, 51501
        x"8C9C",  -- 297        28786, 30847, 32909, 35996, 38060, 40126, 42194, 44262, 46332, 49428, 51501
        x"94AC",  -- 298        28786, 30847, 32909, 35996, 38060, 40126, 42194, 44262, 46332, 49428, 51501
        x"9CBE",  -- 299        28786, 30847, 32909, 35996, 38060, 40126, 42194, 44262, 46332, 49428, 51501
        x"A4D2",  -- 300        28786, 30847, 32909, 35996, 38060, 40126, 42194, 44262, 46332, 49428, 51501
        x"ACE6",  -- 301        28786, 30847, 32909, 35996, 38060, 40126, 42194, 44262, 46332, 49428, 51501
        x"B4FC",  -- 302        28786, 30847, 32909, 35996, 38060, 40126, 42194, 44262, 46332, 49428, 51501
        x"C114",  -- 303        28786, 30847, 32909, 35996, 38060, 40126, 42194, 44262, 46332, 49428, 51501
        x"C92D",  -- 304        28786, 30847, 32909, 35996, 38060, 40126, 42194, 44262, 46332, 49428, 51501
        x"D146",  -- 305        53574, 56674, 58749, 60826, 62903, 63956, 65009, 65049, 64078, 63105, 61103
        x"DD62",  -- 306        53574, 56674, 58749, 60826, 62903, 63956, 65009, 65049, 64078, 63105, 61103
        x"E57D",  -- 307        53574, 56674, 58749, 60826, 62903, 63956, 65009, 65049, 64078, 63105, 61103
        x"ED9A",  -- 308        53574, 56674, 58749, 60826, 62903, 63956, 65009, 65049, 64078, 63105, 61103
        x"F5B7",  -- 309        53574, 56674, 58749, 60826, 62903, 63956, 65009, 65049, 64078, 63105, 61103
        x"F9D4",  -- 310        53574, 56674, 58749, 60826, 62903, 63956, 65009, 65049, 64078, 63105, 61103
        x"FDF1",  -- 311        53574, 56674, 58749, 60826, 62903, 63956, 65009, 65049, 64078, 63105, 61103
        x"FE19",  -- 312        53574, 56674, 58749, 60826, 62903, 63956, 65009, 65049, 64078, 63105, 61103
        x"FA4E",  -- 313        53574, 56674, 58749, 60826, 62903, 63956, 65009, 65049, 64078, 63105, 61103
        x"F681",  -- 314        53574, 56674, 58749, 60826, 62903, 63956, 65009, 65049, 64078, 63105, 61103
        x"EEAF",  -- 315        53574, 56674, 58749, 60826, 62903, 63956, 65009, 65049, 64078, 63105, 61103
        x"E6D9",  -- 316        59097, 56062, 53021, 48951, 44876, 41820, 37736, 34673, 30582, 27514, 24444
        x"DAFE",  -- 317        59097, 56062, 53021, 48951, 44876, 41820, 37736, 34673, 30582, 27514, 24444
        x"CF1D",  -- 318        59097, 56062, 53021, 48951, 44876, 41820, 37736, 34673, 30582, 27514, 24444
        x"BF37",  -- 319        59097, 56062, 53021, 48951, 44876, 41820, 37736, 34673, 30582, 27514, 24444
        x"AF4C",  -- 320        59097, 56062, 53021, 48951, 44876, 41820, 37736, 34673, 30582, 27514, 24444
        x"A35C",  -- 321        59097, 56062, 53021, 48951, 44876, 41820, 37736, 34673, 30582, 27514, 24444
        x"9368",  -- 322        59097, 56062, 53021, 48951, 44876, 41820, 37736, 34673, 30582, 27514, 24444
        x"8771",  -- 323        59097, 56062, 53021, 48951, 44876, 41820, 37736, 34673, 30582, 27514, 24444
        x"7776",  -- 324        59097, 56062, 53021, 48951, 44876, 41820, 37736, 34673, 30582, 27514, 24444
        x"6B7A",  -- 325        59097, 56062, 53021, 48951, 44876, 41820, 37736, 34673, 30582, 27514, 24444
        x"5F7C",  -- 326        59097, 56062, 53021, 48951, 44876, 41820, 37736, 34673, 30582, 27514, 24444
        x"537D",  -- 327        21373, 18302, 16254, 14206, 12158
        x"477E",  -- 328        21373, 18302, 16254, 14206, 12158
        x"3F7E",  -- 329        21373, 18302, 16254, 14206, 12158
        x"377E",  -- 330        21373, 18302, 16254, 14206, 12158
        x"2F7E",  -- 331        21373, 18302, 16254, 14206, 12158
        x"0000",  -- 332 pal    0, 0, 0, 0, -9, -10
        x"0000",  -- 333        0, 0, 0, 0, -9, -10
        x"0000",  -- 334        0, 0, 0, 0, -9, -10
        x"0000",  -- 335        0, 0, 0, 0, -9, -10
        x"FFF7",  -- 336        0, 0, 0, 0, -9, -10
        x"FFF6",  -- 337        0, 0, 0, 0, -9, -10
        x"0043",  -- 338        67, -51, 22, -23, -14, -15
        x"FFCD",  -- 339        67, -51, 22, -23, -14, -15
        x"0016",  -- 340        67, -51, 22, -23, -14, -15
        x"FFE9",  -- 341        67, -51, 22, -23, -14, -15
        x"FFF2",  -- 342        67, -51, 22, -23, -14, -15
        x"FFF1",  -- 343        67, -51, 22, -23, -14, -15
        x"FFCD",  -- 344        -51, 38, -43, 17, -8, -9
        x"0026",  -- 345        -51, 38, -43, 17, -8, -9
        x"FFD5",  -- 346        -51, 38, -43, 17, -8, -9
        x"0011",  -- 347        -51, 38, -43, 17, -8, -9
        x"FFF8",  -- 348        -51, 38, -43, 17, -8, -9
        x"FFF7",  -- 349        -51, 38, -43, 17, -8, -9
        x"FFF5",  -- 350        -11, -49, -37, 3, -10, -11
        x"FFCF",  -- 351        -11, -49, -37, 3, -10, -11
        x"FFDB",  -- 352        -11, -49, -37, 3, -10, -11
        x"0003",  -- 353        -11, -49, -37, 3, -10, -11
        x"FFF6",  -- 354        -11, -49, -37, 3, -10, -11
        x"FFF5",  -- 355        -11, -49, -37, 3, -10, -11
        x"0008",  -- 356        8, -6, -2, 0, -6, -9
        x"FFFA",  -- 357        8, -6, -2, 0, -6, -9
        x"FFFE",  -- 358        8, -6, -2, 0, -6, -9
        x"0000",  -- 359        8, -6, -2, 0, -6, -9
        x"FFFA",  -- 360        8, -6, -2, 0, -6, -9
        x"FFF7",  -- 361        8, -6, -2, 0, -6, -9
        x"FFD6",  -- 362        -42, 106, -57, 33, -19, -16
        x"006A",  -- 363        -42, 106, -57, 33, -19, -16
        x"FFC7",  -- 364        -42, 106, -57, 33, -19, -16
        x"0021",  -- 365        -42, 106, -57, 33, -19, -16
        x"FFED",  -- 366        -42, 106, -57, 33, -19, -16
        x"FFF0",  -- 367        -42, 106, -57, 33, -19, -16
        x"0000",  -- 368 zero   0
        x"0001",  -- 369 one    1
        x"0002",  -- 370 two    2
        x"7FFF",  -- 371 cmax   32767
        x"8000",  -- 372 m32k   -32768
        x"10AA",  -- 373 kcat   4096@cat
        x"10DD",  -- 374 kgoat  4096@goat
        x"F011",  -- 375 k7     -4079
        x"1011",  -- 376 k8     4113
        x"1FDE",  -- 377 k10    8158
        x"0110",  -- 378 ksho   @sho
        x"014C",  -- 379 kpal   @pal
        x"0400",  -- 380 cso    1024
        x"03E0",  -- 381 csq    992
        x"01BB",  -- 382 c443   443
        x"0188",  -- 383 c392   392
        x"0020",  -- 384 c32    32
        x"599F",  -- 385 c22943 22943
        x"0040",  -- 386 c64    64
        x"0100",  -- 387 c256   256
        x"0004",  -- 388 c4     4
        x"0082",  -- 389 c130   130
        x"001C",  -- 390 c28    28
        x"00A0",  -- 391 c160   160
        x"0008",  -- 392 c8     8
        x"0010",  -- 393 c16    16
        x"0048",  -- 394 c72    72
        x"0007",  -- 395 c7     7
        x"07AE",  -- 396 c1966  1966
        x"0018",  -- 397 c24    24
        x"3D70",  -- 398 c15728 15728
        x"6F1A",  -- 399 c28442 28442
        x"6000",  -- 400 c24576 24576
        x"4CCD",  -- 401 c19661 19661
        x"1852",  -- 402 c6226  6226
        x"77C0",  -- 403 c30656 30656
        x"7800",  -- 404 c30720 30720
        x"0C80",  -- 405 c3200  3200
        x"0252",  -- 406 c594   594
        x"2D00",  -- 407 c11520 11520
        x"2580",  -- 408 c9600  9600
        x"DB43",  -- 409 c56131 56131
        x"E638",  -- 410 m6600  -6600
        x"0FA0",  -- 411 c4000  4000
        x"0030",  -- 412 c48    48
        x"FF04",  -- 413 m252   -252
        x"0666",  -- 414 c1638  1638
        x"0708",  -- 415 c1800  1800
        x"0709",  -- 416 c1801  1801
        x"FE38",  -- 417 m456   -456
        x"0168",  -- 418 c360   360
        x"000A",  -- 419 c10    10
        x"0148",  -- 420 c328   328
        x"1FFE",  -- 421 c8190  8190
        x"4380",  -- 422 c17280 17280
        x"CCCD",  -- 423 c52429 52429
        x"1698",  -- 424 c5784  5784
        x"098E",  -- 425 c2446  2446
        x"999A",  -- 426 c39322 39322
        x"50E6",  -- 427 c20710 20710
        x"A661",  -- 428 m22943 -22943
        x"4E20",  -- 429 c20000 20000
        x"FFC7",  -- 430 m57    -57
        x"0092",  -- 431 c146   146
        x"0050",  -- 432 c80    80
        x"0060",  -- 433 c96    96
        x"0002",  -- 434 c2     2
        x"0080",  -- 435 c128   128
        x"000C",  -- 436 c12    12
        x"4000",  -- 437 c16384 16384
        x"00C0",  -- 438 c192   192
        x"003F",  -- 439 c63    63
        x"1400",  -- 440 c5120  5120
        x"0000",  -- 441 nqx    0
        x"0000",  -- 442 nqy    0
        x"0000",  -- 443 nyk    0
        x"0000",  -- 444 nwx    0
        x"0000",  -- 445 nwr    0
        x"0010",  -- 446 dyk    16
        x"0000",  -- 447 ywc    0
        x"0000",  -- 448 it     0
        x"0000",  -- 449 wx0    0
        x"0000",  -- 450 ypp    0
        x"0000",  -- 451 q0y    0
        x"0000",  -- 452 tad    0
        x"0000",  -- 453 tl     0
        x"0000",  -- 454 ofz    0
        x"0000",  -- 455 u      0
        x"0000",  -- 456 kshp   0
        x"0000",  -- 457 s      0
        x"0000",  -- 458 t      0
        x"0000",  -- 459 n      0
        x"0000",  -- 460 blk    0
        x"0008",  -- 461 nxt    8
        x"0007",  -- 462 nxc    7
        x"0000",  -- 463 b      0
        x"0000",  -- 464 v      0
        x"0000",  -- 465 w      0
        x"0000",  -- 466 l      0
        x"0000",  -- 467 m      0
        x"0000",  -- 468 dt     0
        x"0000",  -- 469 wa     0
        x"0000",  -- 470 mb     0
        x"0000",  -- 471 am     0
        x"0000",  -- 472 pt     0
        x"0000",  -- 473 tk     0
        x"0000",  -- 474 still  0
        x"0000",  -- 475 st1    0
        x"0078",  -- 476 tb     120
        x"0000",  -- 477 dz     0
        x"0000",  -- 478 tf     0
        x"0000",  -- 479 far    0
        x"003C",  -- 480 tw     60
        x"03E8",  -- 481 bt     1000
        x"0000",  -- 482 bv     0
        x"35C2",  -- 483 pl     13762
        x"0000",  -- 484 op     0
        x"0000",  -- 485 db     0
        x"0000",  -- 486 q      0
        x"0000",  -- 487 fc     0
        x"0000",  -- 488 k2h    0
        x"0000",  -- 489 k2i    0
        x"0000",  -- 490 k3h    0
        x"0000",  -- 491 kd     0
        x"0000",  -- 492 r      0
        x"0000",  -- 493 ia     0
        x"0000",  -- 494 m2     0
        x"0206",  -- 495 loop   ld   <ff
        x"D20F",  -- 496        jn   s0                 ; (the last eighth)
        x"0209",  -- 497        ld   <row
        x"31CD",  -- 498        sub  nxt
        x"E20F",  -- 499        jp   s0
        x"0209",  -- 500        ld   <row
        x"31CE",  -- 501        sub  nxc
        x"D02A",  -- 502        jn   tab
        x"0185",  -- 503        ld   c130
        x"81CF",  -- 504        st   b
        x"01CF",  -- 505 s1     ld   b
        x"8228",  -- 506        st   >sa
        x"1184",  -- 507        add  c4
        x"81CF",  -- 508        st   b
        x"0208",  -- 509        ld   <li
        x"10A6",  -- 510        add  csu
        x"80A6",  -- 511        st   csu
        x"01CF",  -- 512        ld   b
        x"1186",  -- 513        add  c28
        x"8228",  -- 514        st   >sa
        x"0170",  -- 515        ld   zero
        x"0170",  -- 516        ld   zero
        x"0208",  -- 517        ld   <li
        x"10A7",  -- 518        add  csu+1
        x"80A7",  -- 519        st   csu+1
        x"01CF",  -- 520        ld   b
        x"3187",  -- 521        sub  c160
        x"D1F9",  -- 522        jn   s1
        x"01CE",  -- 523        ld   nxc
        x"1188",  -- 524        add  c8
        x"81CE",  -- 525        st   nxc
        x"C1EF",  -- 526        jmp  loop
        x"01CD",  -- 527 s0     ld   nxt
        x"5006",  -- 528        shr  3
        x"3171",  -- 529        sub  one
        x"8310",  -- 530        st   >x
        x"0490",  -- 531        ld   tbk[b]
        x"81CF",  -- 532        st   b
        x"0170",  -- 533        ld   zero
        x"81C7",  -- 534        st   u
        x"81D0",  -- 535        st   v
        x"81D1",  -- 536        st   w
        x"0189",  -- 537        ld   c16
        x"81CB",  -- 538        st   n
        x"01CF",  -- 539 s2     ld   b
        x"8228",  -- 540        st   >sa
        x"3171",  -- 541        sub  one
        x"81CF",  -- 542        st   b
        x"0208",  -- 543        ld   <li
        x"11D1",  -- 544        add  w
        x"81D1",  -- 545        st   w
        x"020B",  -- 546        ld   <mv
        x"11C7",  -- 547        add  u
        x"81C7",  -- 548        st   u
        x"11D0",  -- 549        add  v
        x"81D0",  -- 550        st   v
        x"01CB",  -- 551        ld   n
        x"3171",  -- 552        sub  one
        x"81CB",  -- 553        st   n
        x"3171",  -- 554        sub  one
        x"E21B",  -- 555        jp   s2
        x"01D1",  -- 556        ld   w
        x"5002",  -- 557        shr  1
        x"11D2",  -- 558        add  l
        x"81D2",  -- 559        st   l
        x"01D0",  -- 560        ld   v
        x"5004",  -- 561        shr  2
        x"1096",  -- 562        add  msm
        x"8096",  -- 563        st   msm
        x"01C7",  -- 564        ld   u
        x"11D3",  -- 565        add  m
        x"81D3",  -- 566        st   m
        x"5002",  -- 567        shr  1
        x"1097",  -- 568        add  msm+1
        x"8097",  -- 569        st   msm+1
        x"01CD",  -- 570        ld   nxt
        x"1188",  -- 571        add  c8
        x"81CD",  -- 572        st   nxt
        x"318A",  -- 573        sub  c72
        x"D1EF",  -- 574        jn   loop
        x"8284",  -- 575        st   >fd
        x"018B",  -- 576        ld   c7
        x"81CE",  -- 577        st   nxc
        x"1171",  -- 578        add  one
        x"81CD",  -- 579        st   nxt
        x"020A",  -- 580        ld   <cls
        x"8310",  -- 581        st   >x
        x"0C74",  -- 582        ld   tdyk[x]
        x"81BE",  -- 583        st   dyk
        x"020A",  -- 584        ld   <cls
        x"E24E",  -- 585        jp   a1
        x"01BE",  -- 586        ld   dyk
        x"1210",  -- 587        add  <a
        x"81BE",  -- 588        st   dyk
        x"0170",  -- 589        ld   zero
        x"5004",  -- 590 a1     shr  2
        x"1171",  -- 591        add  one
        x"81D4",  -- 592        st   dt                 ; sixtieths of a second
        x"009E",  -- 593        ld   rn                 ; chance
        x"109F",  -- 594        add  rn+1
        x"11D2",  -- 595        add  l
        x"81CA",  -- 596        st   t
        x"009F",  -- 597        ld   rn+1
        x"809E",  -- 598        st   rn
        x"01CA",  -- 599        ld   t
        x"809F",  -- 600        st   rn+1
        x"020E",  -- 601        ld   <s9                ; wa < 0: it looks about by itself
        x"D25D",  -- 602        jn   a2
        x"0205",  -- 603        ld   <k6
        x"317C",  -- 604        sub  cso
        x"81D5",  -- 605 a2     st   wa
        x"01D3",  -- 606        ld   m                  ; movement: 2048 = 512 cells
        x"1210",  -- 607        add  <a
        x"1210",  -- 608        add  <a
        x"1210",  -- 609        add  <a
        x"81D6",  -- 610        st   mb
        x"4205",  -- 611        mul  <k6
        x"318C",  -- 612        sub  c1966
        x"7000",  -- 613        cp
        x"118C",  -- 614        add  c1966
        x"81D7",  -- 615        st   am
        x"318D",  -- 616        sub  c24
        x"E26C",  -- 617        jp   a3
        x"0170",  -- 618        ld   zero
        x"C28C",  -- 619        jmp  a6
        x"01D6",  -- 620 a3     ld   mb                 ; how far its middle lies from the place held so far, times its size
        x"4092",  -- 621        mul  pos
        x"81CA",  -- 622        st   t
        x"0096",  -- 623        ld   msm
        x"31CA",  -- 624        sub  t
        x"8098",  -- 625        st   dl
        x"01D6",  -- 626        ld   mb
        x"4093",  -- 627        mul  pos+1
        x"81CA",  -- 628        st   t
        x"0097",  -- 629        ld   msm+1
        x"31CA",  -- 630        sub  t
        x"8099",  -- 631        st   dl+1
        x"01D6",  -- 632 a4     ld   mb                 ; over the size, nearly: both doubled until it is 32768 .. 65535
        x"D283",  -- 633        jn   a5
        x"1210",  -- 634        add  <a
        x"81D6",  -- 635        st   mb
        x"0098",  -- 636        ld   dl
        x"1210",  -- 637        add  <a
        x"8098",  -- 638        st   dl
        x"0099",  -- 639        ld   dl+1
        x"1210",  -- 640        add  <a
        x"8099",  -- 641        st   dl+1
        x"C278",  -- 642        jmp  a4
        x"0203",  -- 643 a5     ld   <k4                ; Nerves: how fast it follows
        x"418E",  -- 644        mul  c15728
        x"118C",  -- 645        add  c1966
        x"81CA",  -- 646        st   t
        x"4098",  -- 647        mul  dl
        x"8098",  -- 648        st   dl
        x"01CA",  -- 649        ld   t
        x"4099",  -- 650        mul  dl+1
        x"C28D",  -- 651        jmp  a7
        x"8098",  -- 652 a6     st   dl
        x"8099",  -- 653 a7     st   dl+1
        x"0205",  -- 654        ld   <k6                ; the light: dark .81 open, bright .19
        x"1210",  -- 655        add  <a
        x"41D2",  -- 656        mul  l
        x"81C7",  -- 657        st   u
        x"0C88",  -- 658        ld   tll[x]
        x"41C7",  -- 659        mul  u
        x"1210",  -- 660        add  <a
        x"81CA",  -- 661        st   t
        x"018F",  -- 662        ld   c28442
        x"31CA",  -- 663        sub  t
        x"3190",  -- 664        sub  c24576
        x"7000",  -- 665        cp
        x"1191",  -- 666        add  c19661
        x"6000",  -- 667        cn
        x"1192",  -- 668        add  c6226
        x"81D8",  -- 669        st   pt
        x"0170",  -- 670        ld   zero
        x"81D2",  -- 671        st   l
        x"81D3",  -- 672        st   m
        x"8096",  -- 673        st   msm
        x"8097",  -- 674        st   msm+1
        x"01D4",  -- 675        ld   dt
        x"81D9",  -- 676        st   tk
        x"01D7",  -- 677 tick   ld   am
        x"3185",  -- 678        sub  c130
        x"E2AF",  -- 679        jp   b2
        x"01D5",  -- 680        ld   wa
        x"D2B9",  -- 681        jn   b3
        x"01DA",  -- 682        ld   still
        x"3193",  -- 683        sub  c30656
        x"7000",  -- 684        cp
        x"1194",  -- 685        add  c30720
        x"C2BA",  -- 686        jmp  b4
        x"01DA",  -- 687 b2     ld   still              ; it moves: suddenly, after a second of rest?
        x"3195",  -- 688        sub  c3200
        x"D2B9",  -- 689        jn   b3
        x"01D7",  -- 690        ld   am
        x"3196",  -- 691        sub  c594
        x"D2B9",  -- 692        jn   b3
        x"0173",  -- 693        ld   cmax
        x"81DB",  -- 694        st   st1
        x"0170",  -- 695        ld   zero
        x"81DC",  -- 696        st   tb
        x"0170",  -- 697 b3     ld   zero
        x"81DA",  -- 698 b4     st   still
        x"3197",  -- 699        sub  c11520             ; three seconds: it dozes off, in five more
        x"6000",  -- 700        cn
        x"31DD",  -- 701        sub  dz
        x"5006",  -- 702        shr  3
        x"11DD",  -- 703        add  dz
        x"81DD",  -- 704        st   dz
        x"01DB",  -- 705        ld   st1
        x"3183",  -- 706        sub  c256
        x"6000",  -- 707        cn
        x"81DB",  -- 708        st   st1
        x"01DE",  -- 709        ld   tf
        x"1171",  -- 710        add  one
        x"81DE",  -- 711        st   tf
        x"0170",  -- 712        ld   zero
        x"81DF",  -- 713        st   far
        x"0171",  -- 714        ld   one
        x"81CB",  -- 715 g1     st   n
        x"8310",  -- 716        st   >x
        x"0492",  -- 717        ld   pos[b]
        x"1498",  -- 718        add  dl[b]
        x"8492",  -- 719        st   pos[b]
        x"01DA",  -- 720        ld   still              ; after a while of nothing it looks back at you
        x"3198",  -- 721        sub  c9600
        x"D2D8",  -- 722        jn   g2
        x"0494",  -- 723        ld   mid[b]
        x"3492",  -- 724        sub  pos[b]
        x"500C",  -- 725        shr  6
        x"1492",  -- 726        add  pos[b]
        x"8492",  -- 727        st   pos[b]
        x"01D5",  -- 728 g2     ld   wa
        x"E2DD",  -- 729        jp   g3
        x"049C",  -- 730        ld   kw[b]
        x"449E",  -- 731        mul  rn[b]
        x"C2F5",  -- 732        jmp  g6
        x"0492",  -- 733 g3     ld   pos[b]
        x"3494",  -- 734        sub  mid[b]
        x"81CA",  -- 735        st   t
        x"E2E2",  -- 736        jp   g4
        x"2210",  -- 737        ldn  <a
        x"81C7",  -- 738 g4     st   u
        x"0199",  -- 739        ld   c56131             ; less and less further out
        x"41C7",  -- 740        mul  u
        x"81D0",  -- 741        st   v
        x"018F",  -- 742        ld   c28442
        x"31D0",  -- 743        sub  v
        x"81D0",  -- 744        st   v
        x"01C7",  -- 745        ld   u
        x"1210",  -- 746        add  <a
        x"41D0",  -- 747        mul  v
        x"81C7",  -- 748        st   u
        x"049A",  -- 749        ld   kg[b]
        x"41C7",  -- 750        mul  u
        x"81C7",  -- 751        st   u
        x"01CA",  -- 752        ld   t
        x"D2F4",  -- 753        jn   g5
        x"21C7",  -- 754        ldn  u
        x"C2F5",  -- 755        jmp  g6
        x"01C7",  -- 756 g5     ld   u
        x"84A0",  -- 757 g6     st   tg[b]
        x"01CB",  -- 758        ld   n
        x"3171",  -- 759        sub  one
        x"E2FD",  -- 760        jp   g7
        x"020D",  -- 761        ld   <s8                ; with the skin on, left and right as in a mirror
        x"E2FD",  -- 762        jp   g7
        x"20A0",  -- 763        ldn  tg
        x"80A0",  -- 764        st   tg
        x"020C",  -- 765 g7     ld   <s7                ; shy: the other way
        x"E301",  -- 766        jp   g8
        x"24A0",  -- 767        ldn  tg[b]
        x"84A0",  -- 768        st   tg[b]
        x"04A0",  -- 769 g8     ld   tg[b]
        x"34A2",  -- 770        sub  fx[b]
        x"E305",  -- 771        jp   g9
        x"2210",  -- 772        ldn  <a
        x"11DF",  -- 773 g9     add  far
        x"81DF",  -- 774        st   far
        x"01CB",  -- 775        ld   n
        x"3171",  -- 776        sub  one
        x"E2CB",  -- 777        jp   g1
        x"01D5",  -- 778        ld   wa
        x"D311",  -- 779        jn   g10
        x"0203",  -- 780        ld   <k4
        x"419A",  -- 781        mul  m6600
        x"119B",  -- 782        add  c4000
        x"31DF",  -- 783        sub  far
        x"D317",  -- 784        jn   g11
        x"01DE",  -- 785 g10    ld   tf
        x"31E0",  -- 786        sub  tw
        x"D328",  -- 787        jn   g12
        x"01DF",  -- 788        ld   far                ; (what chance adds to a jump keeps it from ever resting quite still)
        x"319C",  -- 789        sub  c48
        x"D328",  -- 790        jn   g12
        x"0170",  -- 791 g11    ld   zero
        x"81DE",  -- 792        st   tf
        x"0203",  -- 793        ld   <k4
        x"419D",  -- 794        mul  m252
        x"1187",  -- 795        add  c160
        x"81E0",  -- 796        st   tw
        x"0203",  -- 797        ld   <k4
        x"419E",  -- 798        mul  c1638
        x"81CA",  -- 799        st   t
        x"409E",  -- 800        mul  rn
        x"10A0",  -- 801        add  tg
        x"80A2",  -- 802        st   fx
        x"01CA",  -- 803        ld   t
        x"5002",  -- 804        shr  1
        x"409F",  -- 805        mul  rn+1
        x"10A1",  -- 806        add  tg+1
        x"80A3",  -- 807        st   fx+1
        x"00A2",  -- 808 g12    ld   fx
        x"30A4",  -- 809        sub  gz
        x"5004",  -- 810        shr  2
        x"10A4",  -- 811        add  gz
        x"80A4",  -- 812        st   gz
        x"00A3",  -- 813        ld   fx+1
        x"30A5",  -- 814        sub  gz+1
        x"5004",  -- 815        shr  2
        x"10A5",  -- 816        add  gz+1
        x"80A5",  -- 817        st   gz+1
        x"01E1",  -- 818        ld   bt
        x"319F",  -- 819        sub  c1800
        x"7000",  -- 820        cp
        x"11A0",  -- 821        add  c1801
        x"81E1",  -- 822        st   bt
        x"01DC",  -- 823        ld   tb
        x"3171",  -- 824        sub  one
        x"81DC",  -- 825        st   tb
        x"E34B",  -- 826        jp   h1
        x"01E1",  -- 827        ld   bt
        x"319C",  -- 828        sub  c48
        x"D34B",  -- 829        jn   h1
        x"0170",  -- 830        ld   zero
        x"81E1",  -- 831        st   bt
        x"0203",  -- 832        ld   <k4
        x"41A1",  -- 833        mul  m456
        x"11A2",  -- 834        add  c360
        x"81CA",  -- 835        st   t
        x"009E",  -- 836        ld   rn
        x"41CA",  -- 837        mul  t
        x"81DC",  -- 838        st   tb
        x"01CA",  -- 839        ld   t
        x"5002",  -- 840        shr  1
        x"11DC",  -- 841        add  tb
        x"81DC",  -- 842        st   tb
        x"01E1",  -- 843 h1     ld   bt
        x"31A3",  -- 844        sub  c10
        x"E351",  -- 845        jp   h2
        x"01E2",  -- 846        ld   bv
        x"1195",  -- 847        add  c3200
        x"C358",  -- 848        jmp  h3
        x"01E2",  -- 849 h2     ld   bv
        x"5006",  -- 850        shr  3
        x"81C7",  -- 851        st   u
        x"01E2",  -- 852        ld   bv
        x"31C7",  -- 853        sub  u
        x"31A4",  -- 854        sub  c328
        x"6000",  -- 855        cn
        x"81E2",  -- 856 h3     st   bv
        x"01D8",  -- 857        ld   pt                 ; the pupil follows the light
        x"31E3",  -- 858        sub  pl
        x"500A",  -- 859        shr  5
        x"11E3",  -- 860        add  pl
        x"81E3",  -- 861        st   pl
        x"01D9",  -- 862        ld   tk
        x"3171",  -- 863        sub  one
        x"81D9",  -- 864        st   tk
        x"3171",  -- 865        sub  one
        x"E2A5",  -- 866        jp   tick
        x"00A6",  -- 867        ld   csu
        x"30A8",  -- 868        sub  csm
        x"5008",  -- 869        shr  4
        x"10A8",  -- 870        add  csm
        x"80A8",  -- 871        st   csm
        x"81C7",  -- 872        st   u
        x"00A7",  -- 873        ld   csu+1
        x"30A9",  -- 874        sub  csm+1
        x"5008",  -- 875        shr  4
        x"10A9",  -- 876        add  csm+1
        x"80A9",  -- 877        st   csm+1
        x"81D0",  -- 878        st   v
        x"0170",  -- 879        ld   zero
        x"80A6",  -- 880        st   csu
        x"80A7",  -- 881        st   csu+1
        x"018B",  -- 882        ld   c7
        x"81CB",  -- 883        st   n
        x"01C7",  -- 884 k1     ld   u
        x"E377",  -- 885        jp   k2
        x"2210",  -- 886        ldn  <a
        x"81CA",  -- 887 k2     st   t
        x"01D0",  -- 888        ld   v
        x"E37B",  -- 889        jp   k3
        x"2210",  -- 890        ldn  <a
        x"11CA",  -- 891 k3     add  t
        x"81CA",  -- 892        st   t
        x"31A5",  -- 893        sub  c8190
        x"E389",  -- 894        jp   k4
        x"01C7",  -- 895        ld   u
        x"1210",  -- 896        add  <a
        x"81C7",  -- 897        st   u
        x"01D0",  -- 898        ld   v
        x"1210",  -- 899        add  <a
        x"81D0",  -- 900        st   v
        x"01CB",  -- 901        ld   n
        x"3171",  -- 902        sub  one
        x"81CB",  -- 903        st   n
        x"E374",  -- 904        jp   k1
        x"0190",  -- 905 k4     ld   c24576
        x"31CA",  -- 906        sub  t
        x"81CA",  -- 907        st   t
        x"41C7",  -- 908        mul  u
        x"500A",  -- 909        shr  5
        x"814C",  -- 910        st   pal
        x"5002",  -- 911        shr  1
        x"31A3",  -- 912        sub  c10
        x"814E",  -- 913        st   pal+2
        x"01CA",  -- 914        ld   t
        x"41D0",  -- 915        mul  v
        x"500A",  -- 916        shr  5
        x"814D",  -- 917        st   pal+1
        x"5002",  -- 918        shr  1
        x"11A3",  -- 919        add  c10
        x"814F",  -- 920        st   pal+3
        x"020A",  -- 921        ld   <cls
        x"8310",  -- 922        st   >x
        x"01DD",  -- 923        ld   dz
        x"418F",  -- 924        mul  c28442
        x"81CA",  -- 925        st   t
        x"01DB",  -- 926        ld   st1
        x"4197",  -- 927        mul  c11520
        x"11A6",  -- 928        add  c17280
        x"31CA",  -- 929        sub  t
        x"81C7",  -- 930        st   u
        x"0207",  -- 931        ld   <p12
        x"1210",  -- 932        add  <a
        x"41C7",  -- 933        mul  u
        x"81C7",  -- 934        st   u
        x"020C",  -- 935        ld   <s7
        x"E3AC",  -- 936        jp   j1
        x"01A7",  -- 937        ld   c52429
        x"41C7",  -- 938        mul  u
        x"81C7",  -- 939        st   u
        x"01C7",  -- 940 j1     ld   u
        x"3191",  -- 941        sub  c19661
        x"7000",  -- 942        cp
        x"1191",  -- 943        add  c19661
        x"81C7",  -- 944        st   u
        x"1210",  -- 945        add  <a
        x"41E2",  -- 946        mul  bv
        x"81CA",  -- 947        st   t
        x"01C7",  -- 948        ld   u
        x"31CA",  -- 949        sub  t
        x"81E4",  -- 950        st   op
        x"41A8",  -- 951        mul  c5784
        x"31A2",  -- 952        sub  c360
        x"81CA",  -- 953        st   t
        x"01A9",  -- 954        ld   c2446
        x"40A5",  -- 955        mul  gz+1
        x"31CA",  -- 956        sub  t
        x"2210",  -- 957        ldn  <a
        x"8704",  -- 958        st   >hu
        x"81CA",  -- 959        st   t
        x"0C80",  -- 960        ld   ths[x]
        x"41CA",  -- 961        mul  t
        x"8701",  -- 962        st   >hup
        x"01E4",  -- 963        ld   op
        x"41A0",  -- 964        mul  c1801
        x"11A4",  -- 965        add  c328
        x"81CA",  -- 966        st   t
        x"017C",  -- 967        ld   cso
        x"40A5",  -- 968        mul  gz+1
        x"11CA",  -- 969        add  t
        x"8702",  -- 970        st   >hl
        x"81CA",  -- 971        st   t
        x"0C80",  -- 972        ld   ths[x]
        x"41CA",  -- 973        mul  t
        x"8690",  -- 974        st   >hlp
        x"01E4",  -- 975        ld   op
        x"319E",  -- 976        sub  c1638
        x"6000",  -- 977        cn
        x"31A5",  -- 978        sub  c8190
        x"7000",  -- 979        cp
        x"11A5",  -- 980        add  c8190
        x"1210",  -- 981        add  <a
        x"1210",  -- 982        add  <a
        x"81CA",  -- 983        st   t
        x"01AA",  -- 984        ld   c39322
        x"41CA",  -- 985        mul  t
        x"11CA",  -- 986        add  t
        x"3191",  -- 987        sub  c19661
        x"81C7",  -- 988        st   u
        x"E3DF",  -- 989        jp   j2
        x"2210",  -- 990        ldn  <a
        x"81E5",  -- 991 j2     st   db
        x"0C84",  -- 992        ld   til[x]
        x"81D1",  -- 993        st   w
        x"5002",  -- 994        shr  1                  ; (not shorter than the painter's numbers can say)
        x"31E5",  -- 995        sub  db
        x"6000",  -- 996        cn
        x"11E5",  -- 997        add  db
        x"1171",  -- 998        add  one
        x"81E5",  -- 999        st   db
        x"0183",  -- 1000        ld   c256
        x"81CF",  -- 1001        st   b
        x"0170",  -- 1002        ld   zero
        x"81E6",  -- 1003        st   q
        x"01D1",  -- 1004 j3     ld   w                  ; 1 / length, a division
        x"31E5",  -- 1005        sub  db
        x"D3F3",  -- 1006        jn   j4
        x"81D1",  -- 1007        st   w
        x"01E6",  -- 1008        ld   q
        x"11CF",  -- 1009        add  b
        x"81E6",  -- 1010        st   q
        x"01E5",  -- 1011 j4     ld   db
        x"5002",  -- 1012        shr  1
        x"81E5",  -- 1013        st   db
        x"01CF",  -- 1014        ld   b
        x"5002",  -- 1015        shr  1
        x"81CF",  -- 1016        st   b
        x"3171",  -- 1017        sub  one
        x"E3EC",  -- 1018        jp   j3
        x"01C7",  -- 1019        ld   u
        x"E400",  -- 1020        jp   j5
        x"01E6",  -- 1021        ld   q
        x"1174",  -- 1022        add  m32k               ; (this sign says: hanging)
        x"C401"   -- 1023        jmp  j6
        -- >>>
    );
    signal r_ph : t_p2 := (
        -- <<2 made from the lines above: the words from 1024 on
        x"01E6",  -- 1024 j5     ld   q
        x"8688",  -- 1025 j6     st   >ilu
        x"00A4",  -- 1026        ld   gz
        x"E405",  -- 1027        jp   j7
        x"2210",  -- 1028        ldn  <a
        x"4210",  -- 1029 j7     mul  <a
        x"1210",  -- 1030        add  <a
        x"1181",  -- 1031        add  c22943
        x"81CA",  -- 1032        st   t
        x"4C7C",  -- 1033        mul  tqs[x]
        x"8710",  -- 1034        st   >qsx
        x"21CA",  -- 1035        ldn  t
        x"81CA",  -- 1036        st   t
        x"0C78",  -- 1037        ld   tx0[x]
        x"10A4",  -- 1038        add  gz
        x"1210",  -- 1039        add  <a
        x"41CA",  -- 1040        mul  t
        x"81B9",  -- 1041        st   nqx
        x"00A5",  -- 1042        ld   gz+1
        x"1210",  -- 1043        add  <a
        x"11AB",  -- 1044        add  c20710
        x"41AC",  -- 1045        mul  m22943
        x"81C3",  -- 1046        st   q0y
        x"0199",  -- 1047        ld   c56131
        x"40A5",  -- 1048        mul  gz+1
        x"318C",  -- 1049        sub  c1966
        x"81BF",  -- 1050        st   ywc
        x"0199",  -- 1051        ld   c56131
        x"40A4",  -- 1052        mul  gz
        x"318C",  -- 1053        sub  c1966
        x"1C78",  -- 1054        add  tx0[x]
        x"5006",  -- 1055        shr  3
        x"81CA",  -- 1056        st   t
        x"01A3",  -- 1057        ld   c10
        x"31CA",  -- 1058        sub  t
        x"81C1",  -- 1059        st   wx0
        x"018C",  -- 1060        ld   c1966
        x"40A4",  -- 1061        mul  gz
        x"117C",  -- 1062        add  cso
        x"8630",  -- 1063        st   >so
        x"019E",  -- 1064        ld   c1638
        x"40A5",  -- 1065        mul  gz+1
        x"117D",  -- 1066        add  csq
        x"8628",  -- 1067        st   >sq
        x"01BE",  -- 1068        ld   dyk
        x"31A6",  -- 1069        sub  c17280
        x"81CA",  -- 1070        st   t
        x"5002",  -- 1071        shr  1
        x"31BE",  -- 1072        sub  dyk
        x"81BB",  -- 1073        st   nyk
        x"01CA",  -- 1074        ld   t
        x"11AD",  -- 1075        add  c20000
        x"31BE",  -- 1076        sub  dyk
        x"31BE",  -- 1077        sub  dyk
        x"81C2",  -- 1078        st   ypp
        x"8282",  -- 1079        st   >tk
        x"0C80",  -- 1080        ld   ths[x]
        x"41CA",  -- 1081        mul  t
        x"1210",  -- 1082        add  <a
        x"8222",  -- 1083        st   >yp
        x"8282",  -- 1084        st   >tk
        x"0204",  -- 1085        ld   <k5
        x"41AE",  -- 1086        mul  m57
        x"11AF",  -- 1087        add  c146
        x"81CA",  -- 1088        st   t
        x"0204",  -- 1089        ld   <k5
        x"41CA",  -- 1090        mul  t
        x"1184",  -- 1091        add  c4
        x"81CA",  -- 1092        st   t
        x"0205",  -- 1093        ld   <k6
        x"1210",  -- 1094        add  <a
        x"41CA",  -- 1095        mul  t
        x"8682",  -- 1096        st   >k5s
        x"0205",  -- 1097        ld   <k6
        x"41B0",  -- 1098        mul  c80
        x"8681",  -- 1099        st   >k6s
        x"0170",  -- 1100        ld   zero
        x"81CC",  -- 1101        st   blk
        x"0203",  -- 1102        ld   <k4
        x"4203",  -- 1103        mul  <k4
        x"41B1",  -- 1104        mul  c96
        x"11B2",  -- 1105        add  c2
        x"81CA",  -- 1106        st   t
        x"020F",  -- 1107        ld   <s10
        x"E459",  -- 1108        jp   l1
        x"0184",  -- 1109        ld   c4
        x"81CC",  -- 1110        st   blk
        x"0170",  -- 1111        ld   zero
        x"81CA",  -- 1112        st   t
        x"01CA",  -- 1113 l1     ld   t
        x"8684",  -- 1114        st   >vw
        x"01E7",  -- 1115        ld   fc
        x"11D4",  -- 1116        add  dt
        x"81E7",  -- 1117        st   fc
        x"8224",  -- 1118        st   >fc
        x"0201",  -- 1119        ld   <k2                ; 0 .. 5: six numbers each. (It takes four steps of the knob to change it)
        x"31E8",  -- 1120        sub  k2h
        x"E463",  -- 1121        jp   l2
        x"2210",  -- 1122        ldn  <a
        x"31B3",  -- 1123 l2     sub  c128
        x"D469",  -- 1124        jn   l3
        x"0201",  -- 1125        ld   <k2
        x"81E8",  -- 1126        st   k2h
        x"41B4",  -- 1127        mul  c12
        x"81E9",  -- 1128        st   k2i
        x"01E9",  -- 1129 l3     ld   k2i
        x"1210",  -- 1130        add  <a
        x"11E9",  -- 1131        add  k2i
        x"1210",  -- 1132        add  <a
        x"117B",  -- 1133        add  kpal
        x"C059",  -- 1134        jmp  cols
        x"0200",  -- 1135 field2 ld   <k1
        x"31B5",  -- 1136        sub  c16384
        x"E477",  -- 1137        jp   p1
        x"11B5",  -- 1138        add  c16384
        x"1210",  -- 1139        add  <a
        x"1210",  -- 1140        add  <a
        x"41E3",  -- 1141        mul  pl
        x"C480",  -- 1142        jmp  p2
        x"1210",  -- 1143 p1     add  <a
        x"1210",  -- 1144        add  <a
        x"81CA",  -- 1145        st   t
        x"0173",  -- 1146        ld   cmax
        x"31E3",  -- 1147        sub  pl
        x"81C7",  -- 1148        st   u
        x"01CA",  -- 1149        ld   t
        x"41C7",  -- 1150        mul  u
        x"11E3",  -- 1151        add  pl
        x"81C7",  -- 1152 p2     st   u
        x"01DB",  -- 1153        ld   st1
        x"418E",  -- 1154        mul  c15728
        x"11C7",  -- 1155        add  u
        x"3173",  -- 1156        sub  cmax
        x"7000",  -- 1157        cp
        x"1173",  -- 1158        add  cmax
        x"1210",  -- 1159        add  <a
        x"81EE",  -- 1160        st   m2
        x"0175",  -- 1161        ld   kcat
        x"81C8",  -- 1162        st   kshp
        x"0202",  -- 1163        ld   <k3
        x"31EA",  -- 1164        sub  k3h
        x"E48F",  -- 1165        jp   l4
        x"2210",  -- 1166        ldn  <a
        x"31B3",  -- 1167 l4     sub  c128
        x"D495",  -- 1168        jn   l5
        x"0202",  -- 1169        ld   <k3
        x"81EA",  -- 1170        st   k3h
        x"501A",  -- 1171        shr  13
        x"81EB",  -- 1172        st   kd
        x"01EB",  -- 1173 l5     ld   kd
        x"3172",  -- 1174        sub  two
        x"D49A",  -- 1175        jn   p3
        x"0176",  -- 1176        ld   kgoat
        x"81C8",  -- 1177        st   kshp
        x"019C",  -- 1178 p3     ld   c48
        x"81D1",  -- 1179        st   w
        x"81CF",  -- 1180        st   b
        x"0189",  -- 1181        ld   c16
        x"81C7",  -- 1182        st   u
        x"2170",  -- 1183        ldn  zero
        x"81E5",  -- 1184        st   db
        x"0170",  -- 1185        ld   zero
        x"81E6",  -- 1186        st   q
        x"01EB",  -- 1187 o2     ld   kd
        x"3171",  -- 1188        sub  one
        x"D4C8",  -- 1189        jn   o4
        x"3172",  -- 1190        sub  two
        x"D046",  -- 1191        jn   olist
        x"01E6",  -- 1192        ld   q                 ; star: five rays
        x"E4AB",  -- 1193        jp   o3
        x"2210",  -- 1194        ldn  <a
        x"2210",  -- 1195 o3     ldn  <a
        x"1173",  -- 1196        add  cmax
        x"6000",  -- 1197        cn
        x"81CA",  -- 1198        st   t
        x"41CA",  -- 1199        mul  t
        x"81D0",  -- 1200        st   v
        x"1210",  -- 1201        add  <a
        x"41CA",  -- 1202        mul  t
        x"81C9",  -- 1203        st   s
        x"01D0",  -- 1204        ld   v
        x"1210",  -- 1205        add  <a
        x"31C9",  -- 1206        sub  s
        x"1210",  -- 1207        add  <a
        x"1210",  -- 1208        add  <a
        x"81D0",  -- 1209        st   v
        x"01EE",  -- 1210        ld   m2
        x"4196",  -- 1211        mul  c594
        x"11B6",  -- 1212        add  c192
        x"81CA",  -- 1213        st   t
        x"01D0",  -- 1214        ld   v
        x"41CA",  -- 1215        mul  t
        x"81CA",  -- 1216        st   t
        x"01EE",  -- 1217        ld   m2
        x"4196",  -- 1218        mul  c594
        x"1183",  -- 1219        add  c256
        x"11CA",  -- 1220        add  t
        x"81EC",  -- 1221        st   r
        x"019C",  -- 1222        ld   c48
        x"C4CD",  -- 1223        jmp  o5
        x"01EE",  -- 1224 o4     ld   m2                 ; round
        x"417C",  -- 1225        mul  cso
        x"11A4",  -- 1226        add  c328
        x"81EC",  -- 1227        st   r
        x"01B7",  -- 1228        ld   c63
        x"81C9",  -- 1229 o5     st   s
        x"01EC",  -- 1230        ld   r
        x"81EC",  -- 1231 owr    st   r
        x"01D1",  -- 1232        ld   w
        x"11B3",  -- 1233        add  c128
        x"8230",  -- 1234        st   >ta
        x"01EC",  -- 1235        ld   r
        x"8250",  -- 1236        st   >out
        x"01D1",  -- 1237        ld   w
        x"11B6",  -- 1238        add  c192
        x"8230",  -- 1239        st   >ta
        x"01C9",  -- 1240        ld   s
        x"8250",  -- 1241        st   >out
        x"01CF",  -- 1242        ld   b
        x"11B3",  -- 1243        add  c128
        x"8230",  -- 1244        st   >ta
        x"01EC",  -- 1245        ld   r
        x"8250",  -- 1246        st   >out
        x"01CF",  -- 1247        ld   b
        x"11B6",  -- 1248        add  c192
        x"8230",  -- 1249        st   >ta
        x"01C9",  -- 1250        ld   s
        x"8250",  -- 1251        st   >out
        x"01CF",  -- 1252        ld   b
        x"3171",  -- 1253        sub  one
        x"81CF",  -- 1254        st   b
        x"01D1",  -- 1255        ld   w
        x"1171",  -- 1256        add  one
        x"81D1",  -- 1257        st   w
        x"3182",  -- 1258        sub  c64
        x"D4ED",  -- 1259        jn   o6
        x"81D1",  -- 1260        st   w
        x"01E6",  -- 1261 o6     ld   q
        x"11B8",  -- 1262        add  c5120
        x"81E6",  -- 1263        st   q
        x"01C7",  -- 1264        ld   u
        x"11E5",  -- 1265        add  db
        x"81C7",  -- 1266        st   u
        x"E4F7",  -- 1267        jp   o7
        x"0171",  -- 1268        ld   one
        x"81C7",  -- 1269        st   u
        x"81E5",  -- 1270        st   db
        x"01CF",  -- 1271 o7     ld   b
        x"3189",  -- 1272        sub  c16
        x"E4A3",  -- 1273        jp   o2
        x"C1EF",  -- 1274        jmp  loop
        others => x"0000"
        -- >>2
    );
    ---------------------------------------------------------------------------

    signal s_pmq, s_phq : std_logic_vector(15 downto 0) := (others => '0');
    signal s_f00, s_f01, s_f10, s_f11 : std_logic_vector(3 downto 0) := (others => '0');
    signal s_wq, s_rdq, s_prq, s_kq, s_lrq, s_lvq, s_suq, s_lnq, s_tyq : std_logic_vector(15 downto 0) := (others => '0');
    signal s_rmeq, s_rmoq : std_logic_vector(3 downto 0) := (others => '0');
    signal s_rcq  : std_logic_vector(7 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_w   : signal is true;
    attribute no_rw_check of r_lv  : signal is true;
    attribute no_rw_check of r_su  : signal is true;
    attribute no_rw_check of r_rme : signal is true;
    attribute no_rw_check of r_rmo : signal is true;
    attribute no_rw_check of r_rc  : signal is true;
    attribute no_rw_check of r_ln  : signal is true;
    attribute no_rw_check of r_ty  : signal is true;
    attribute no_rw_check of r_pm  : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_vc   : std_logic_vector(1 downto 0) := "00";            -- lines a frame: 1080 / 720 / 576 / 480
    signal s_il   : std_logic := '0';                                -- interlaced: half the lines a field
    signal s_sd   : std_logic := '0';
    signal s_slow : std_logic := '0';                                -- 24 .. 30 fields a second (else 50 / 60)
    signal s_vstep : unsigned(2 downto 0) := "010";                  -- u a pixel, in halves
    signal s_720  : std_logic := '0';
    signal s_wm1  : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_we   : unsigned(10 downto 0) := to_unsigned(1977, 11);  -- s_x when the last pixel is about to leave
    signal s_inc  : unsigned(15 downto 0) := to_unsigned(3641, 16);  -- rows of cells a line, 0.16
    signal s_ci   : unsigned(2 downto 0) := "010";                   -- thirtieths of a cell a pixel
    signal s_kw   : unsigned(4 downto 0) := to_unsigned(23, 5);      -- a knot's width - 1
    signal s_ii   : unsigned(3 downto 0) := to_unsigned(12, 4);      -- clocks for a lash - 1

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
    signal s1_u, s2_u, s1_v, s2_v : unsigned(9 downto 2) := (others => '0');
    signal s1_hs, s1_vs, s1_fn, s2_hs, s2_vs, s2_fn : std_logic := '0';
    signal s3_c   : std_logic_vector(5 downto 0) := (others => '0'); -- colour with its source chosen, signed: Cb of even pixels, Cr of odd ones
    signal s5_y   : unsigned(7 downto 0) := (others => '0');
    signal s_av   : std_logic_vector(7 downto 5) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';                                -- field start (no avid for 1024 clocks)
    signal s_x    : unsigned(10 downto 0) := (others => '0');        -- the pixel at t5
    signal s_ep   : unsigned(3 downto 0);                            -- the clock within 16 pixels
    signal s_pre  : unsigned(3 downto 0) := "0000";
    signal s_ln   : unsigned(1 downto 0) := (others => '0');         -- the active line
    signal s_x39, s_x27 : std_logic := '0';                          -- s_x is there
    signal s_go   : std_logic := '0';                                -- the processor may set up the next line
    signal s_ls   : std_logic := '0';                                -- a line has left the pipe
    signal s_c0, s_c1 : std_logic := '0';
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0'); -- S7 .. S11
    signal p_av   : std_logic_vector(67 downto 64) := (others => '0');
    signal p_hs, p_vs : std_logic_vector(67 downto 55) := (others => '1');

    -- Osc
    signal o_vx   : unsigned(12 downto 0) := (others => '0');
    signal o_ra, o_rb, o_pa, o_pb : unsigned(9 downto 0) := (others => '0');
    signal o_ta, o_tb : unsigned(7 downto 0) := (others => '0');
    signal o_s    : unsigned(8 downto 0) := (others => '0');
    signal s4_oy  : unsigned(7 downto 0) := to_unsigned(16, 8);
    signal s4_ou, s4_ov : signed(7 downto 0) := (others => '0');

    -- cells coming in
    signal k_fy   : unsigned(21 downto 0) := (others => '0');        -- rows of cells, 6.16, at this line
    signal k_ln   : unsigned(3 downto 0) := (others => '0');         -- lines of the row so far, stops at 8
    signal k_cnt, k_fst, k_lst : std_logic := '0';                   -- this line counts; the first, the last that does
    signal h_h    : unsigned(4 downto 0) := (others => '0');
    signal h_n    : unsigned(3 downto 0) := (others => '0');         -- pixel of the cell, stops at 15
    signal h_col, h_w, h_w2 : unsigned(6 downto 0) := (others => '0');
    signal h_e    : std_logic := '0';                                -- a cell is done, h_w = its column
    signal h_y, h_yl : unsigned(10 downto 0) := (others => '0');
    signal h_a0, h_a1, h_u, h_v : signed(7 downto 0) := (others => '0');
    signal h_ap   : std_logic := '0';
    signal z      : std_logic_vector(10 downto 1) := (others => '0');
    signal u_a, u_a1, u_a2, u_wa, s_sa : unsigned(7 downto 0) := (others => '0');
    signal u_v, u_v1, u_v2, u_n, u_n1, u_n2, u_cp, u_cp1, u_cp2, u_we : std_logic := '0';
    signal u_t, u_t1, u_t2 : std_logic_vector(1 downto 0) := "00";
    signal u_q, u_q2, u_wd : std_logic_vector(15 downto 0) := (others => '0');
    signal z_t1, z_t2, z_d : signed(9 downto 0) := (others => '0');
    signal z_n, z_old, z_old1, z_co : unsigned(3 downto 0) := (others => '0');
    signal z_mv   : std_logic := '0';
    signal r_we, r_wo : std_logic := '0';
    signal r_wa   : std_logic_vector(11 downto 0) := (others => '0');
    signal z_cu   : std_logic_vector(3 downto 0) := (others => '0');
    signal z_cwd  : std_logic_vector(7 downto 0) := (others => '0');
    signal z_cwe  : std_logic := '0';
    signal z_cwa  : std_logic_vector(8 downto 0) := (others => '0');

    -- polar coordinates
    signal q_x, q_y : signed(20 downto 0) := (others => '0');        -- 4974 = the iris's edge, 5 more bits below the point
    signal s_qsx  : unsigned(14 downto 0) := (others => '0');        -- their steps for 16 pixels
    signal a_x    : unsigned(14 downto 0) := (others => '0');
    signal a_y    : signed(16 downto 0) := (others => '0');
    signal a_sx   : std_logic := '0';
    signal a_s    : std_logic_vector(13 downto 0) := (others => '0');
    signal s_r1   : unsigned(11 downto 0) := (others => '0');        -- distance, 2048 = the iris's edge
    signal s_an   : unsigned(13 downto 0) := (others => '0');        -- angle, 16384 a turn
    signal l_ad   : unsigned(13 downto 0) := (others => '0');
    signal l_f1   : unsigned(5 downto 0) := (others => '0');
    signal l_wa   : unsigned(7 downto 0) := (others => '0');
    signal l_w1, l_w2 : signed(13 downto 0) := (others => '0');
    signal m_a, m_q, s_m : signed(13 downto 0) := (others => '0');
    signal m_b    : unsigned(5 downto 0) := (others => '0');
    signal m_p    : signed(16 downto 0) := (others => '0');
    signal l_aw   : unsigned(13 downto 0) := (others => '0');
    signal l_dr   : signed(12 downto 0) := (others => '0');
    signal l_ra   : unsigned(7 downto 0) := (others => '0');
    signal l_v1   : signed(10 downto 0) := (others => '0');

    -- straight lines between the points: a step, and where it has got to (four more bits below the point)
    signal n_aws  : signed(13 downto 0) := (others => '0');
    signal n_aw   : unsigned(17 downto 0) := (others => '0');
    signal n_rs   : signed(13 downto 0) := (others => '0');
    signal n_r    : unsigned(16 downto 0) := (others => '0');
    signal n_ps   : signed(13 downto 0) := (others => '0');
    signal n_p    : signed(16 downto 0) := (others => '0');
    signal n_gs   : signed(8 downto 0) := (others => '0');
    signal n_g    : signed(12 downto 0) := (others => '0');

    -- fibres
    signal i_e, i_o : unsigned(8 downto 0) := (others => '0');
    signal i_p0, i_p1 : std_logic := '0';
    signal i_f1, i_f2, i_f3, i_f4 : unsigned(3 downto 0) := (others => '0');
    signal i_g5, i_g6 : unsigned(3 downto 0) := (others => '0');
    signal i_a0, i_a1, i_b0, i_b1, i_c0, i_c1 : unsigned(3 downto 0) := (others => '0');
    signal i_d0, i_d1 : signed(4 downto 0) := (others => '0');
    signal i_h0, i_h1, i_h2, i_tx : unsigned(7 downto 0) := (others => '0');
    signal i_dh   : signed(8 downto 0) := (others => '0');

    -- veins
    signal e_a3   : unsigned(15 downto 0) := (others => '0');
    signal e_aw   : unsigned(13 downto 0) := (others => '0');
    signal e_ph   : unsigned(18 downto 0) := (others => '0');
    signal e_f    : unsigned(6 downto 0) := (others => '0');
    signal e_h    : unsigned(2 downto 0) := (others => '0');
    signal e_vd, e_vd1 : unsigned(12 downto 0) := (others => '0');
    signal e_w    : unsigned(4 downto 0) := (others => '0');
    signal e_ww   : unsigned(9 downto 0) := (others => '0');
    signal e_s    : signed(13 downto 0) := (others => '0');
    signal e_c    : unsigned(2 downto 0) := (others => '0');
    signal s_vw   : unsigned(4 downto 0) := (others => '0');

    -- lids
    signal d_n : unsigned(4 downto 0) := (others => '0');
    signal d_o    : unsigned(5 downto 0) := (others => '0');
    signal d_run, d_ho, d_pu, d_pl, d_pu1, d_pl1, d_hf : std_logic := '0';
    signal d_kk   : unsigned(6 downto 0) := (others => '0');
    signal d_yk   : signed(14 downto 0) := (others => '0');          -- the line, in 1/8 u
    signal d_ka   : unsigned(7 downto 0) := (others => '0');
    signal d_m1, d_m2, d_lo, d_lo2 : std_logic := '0';
    signal d_g1, d_g2 : unsigned(1 downto 0) := "00";
    signal d_a    : signed(14 downto 0) := (others => '0');
    signal d_b    : unsigned(4 downto 0) := (others => '0');
    signal d_p    : signed(19 downto 0) := (others => '0');
    signal d_ac   : signed(15 downto 0) := (others => '0');
    signal d_st   : unsigned(8 downto 0) := (others => '0');
    signal d_cc   : std_logic_vector(7 downto 0) := (others => '0');
    signal d_df   : signed(15 downto 0) := (others => '0');
    signal d_ls, d_is : signed(15 downto 0) := (others => '0');
    signal d_ss   : signed(11 downto 0) := (others => '0');
    signal d_l    : signed(17 downto 0) := (others => '0');          -- above the lower lid, 1/8 u and four more bits, at F5
    signal d_i    : signed(18 downto 0) := (others => '0');          -- below the upper lid, over the lid's width, at F7
    signal d_s    : unsigned(12 downto 0) := (others => '0');        -- shade
    signal s_hu   : signed(11 downto 0) := (others => '0');
    signal s_hl   : unsigned(10 downto 0) := (others => '0');

    -- lashes: a stroke
    signal t_k    : std_logic_vector(20 downto 0) := (others => '0');
    signal t_on, t_ab, t_lw, t_mi, t_ml, t_l3, t_l4, t_l5, t_va, t_l1, t_l2, t_un, t_us, t_v1, t_v2, t_m1, t_m2, t_mm, t_nw, t_wr, t_fs, t_s2 : std_logic := '0';
    signal t_dy   : unsigned(1 downto 0) := "00";
    signal t_sl   : unsigned(3 downto 0) := (others => '0');
    signal t_kl, t_kn, t_kq, t_kh : unsigned(6 downto 0) := (others => '0');
    signal t_k3, t_kc, t_kd : unsigned(1 downto 0) := "00";          -- the knot's place among three
    signal t_lu, t_ll : unsigned(8 downto 0) := (others => '0');
    signal t_y    : signed(15 downto 0) := (others => '0');
    signal t_d    : signed(12 downto 0) := (others => '0');
    signal t_h    : unsigned(9 downto 0) := (others => '0');
    signal t_ra   : unsigned(7 downto 0) := (others => '0');
    signal t_rc   : std_logic_vector(15 downto 0) := (others => '0');
    signal t_xb, t_x, t_lf, t_rt : signed(13 downto 0) := (others => '0');
    signal t_u    : signed(6 downto 0) := (others => '0');
    signal t_cb, t_wd : unsigned(5 downto 0) := (others => '0');
    signal t_ma   : unsigned(9 downto 0) := (others => '0');
    signal t_mb   : unsigned(8 downto 0) := (others => '0');
    signal t_pl   : unsigned(13 downto 0) := (others => '0');
    signal t_ph   : unsigned(14 downto 0) := (others => '0');
    signal s_pp   : unsigned(18 downto 0) := (others => '0');
    signal s_pt, t_t, t_g : unsigned(6 downto 0) := (others => '0');
    signal t_wc   : unsigned(1 downto 0) := "00";
    signal s_kr, s_sl : unsigned(6 downto 0) := (others => '0');
    signal s_ydy  : unsigned(6 downto 0) := (others => '0');
    signal s_hup  : signed(10 downto 0) := (others => '0');
    signal s_hlp  : unsigned(9 downto 0) := (others => '0');
    signal s_ilu, s_ill : unsigned(8 downto 0) := (others => '0');
    signal s_yl0  : unsigned(6 downto 0) := (others => '0');
    signal s_hang : std_logic := '0';
    -- its span on the line
    signal b_z, b_on : std_logic := '0';
    signal b_w, y_a, y_a1, y_wa : unsigned(8 downto 0) := (others => '0');
    signal y_w, y_go, y_f, y_m, y_m1, y_l, y_l1, y_id, y_r, y_r1, y_c, y_c1, y_we : std_logic := '0';
    signal y_n, y_e : signed(9 downto 0) := (others => '0');
    signal y_ns, y_ne, y_s, y_t : unsigned(3 downto 0) := (others => '0');
    signal y_ge, y_le, y_d, y_q : std_logic_vector(15 downto 0) := (others => '0');
    signal s_l4   : std_logic_vector(3 downto 0);
    signal s_cov  : unsigned(1 downto 0);
    signal b_c    : unsigned(2 downto 0) := (others => '0');
    signal b_st   : signed(6 downto 0) := (others => '0');
    signal b_a    : unsigned(8 downto 0) := (others => '0');

    -- the room
    signal s_so, s_sq : std_logic_vector(10 downto 0) := (others => '0');  -- where the middle lies, sixteenths of a cell
    signal f_xs   : signed(11 downto 0) := (others => '0');
    signal f_ys   : signed(10 downto 0) := (others => '0');
    signal f_x    : unsigned(15 downto 0) := (others => '0');       -- (the last bit: beside the picture)
    signal f_y    : unsigned(14 downto 0) := (others => '0');
    signal f_c    : unsigned(6 downto 0) := (others => '0');
    signal f_e, f_o : unsigned(4 downto 0) := (others => '0');
    signal f_h, f_h1, f_h2, f_h3, f_h4 : std_logic := '0';
    signal f_me, f_mo : unsigned(3 downto 0) := (others => '0');
    signal f_f0, f_f1 : unsigned(3 downto 0) := (others => '0');
    signal f_ep, f_op, f_e1, f_o1, f_e2, f_o2, f_e3, s_rm : unsigned(7 downto 0) := (others => '0');
    signal f_d    : signed(8 downto 0) := (others => '0');
    signal f_s0   : unsigned(6 downto 0) := (others => '0');
    signal f_sm   : unsigned(7 downto 0) := (others => '0');
    signal f_fd   : unsigned(4 downto 0) := (others => '0');
    signal f_g    : unsigned(10 downto 0) := (others => '0');
    signal s_k5, s_k6, s_rst : unsigned(5 downto 0) := (others => '0');
    signal f_ca   : unsigned(8 downto 0) := (others => '0');
    signal s_rcc  : std_logic_vector(3 downto 0) := (others => '0');

    -- the window
    signal w_px, w_ax : signed(11 downto 0) := (others => '0');
    signal w_row, s_wn : unsigned(2 downto 0) := (others => '0');

    -- the picture
    signal x_wh   : std_logic_vector(9 downto 5) := (others => '0');
    signal x_bk   : std_logic := '0';                                 -- in the pupil
    signal x_pb   : unsigned(4 downto 0) := (others => '0');
    signal x_pc   : signed(10 downto 0) := (others => '0');
    signal x_1    : signed(12 downto 0) := (others => '0');
    signal x_2    : unsigned(9 downto 0) := (others => '0');
    signal x_4    : signed(9 downto 0) := (others => '0');
    signal x_3, x_5 : signed(12 downto 0) := (others => '0');
    signal x_in   : std_logic_vector(13 downto 8) := (others => '0');     -- between the lids
    signal x_z10  : unsigned(1 downto 0) := "00";
    signal x_ix   : unsigned(7 downto 0) := (others => '0');
    signal x_z12  : unsigned(1 downto 0) := "00";
    signal s_col  : std_logic_vector(31 downto 0) := (others => '0'); -- the iris's Cb and Cr, the ruff's
    signal x_cs   : signed(7 downto 0) := (others => '0');
    signal x_sa   : unsigned(5 downto 0) := (others => '0');
    signal x_ql, x_qh : signed(10 downto 0) := (others => '0');
    signal x_ya   : unsigned(9 downto 0) := (others => '0');
    signal x_ca   : signed(7 downto 0) := (others => '0');
    signal x_lo   : std_logic_vector(9 downto 6) := (others => '0');
    signal x_dn, x_nr : std_logic := '0';
    signal x_l6, x_l7, x_pa : unsigned(7 downto 0) := (others => '0');
    signal x_g6, x_g7 : unsigned(1 downto 0) := "00";
    signal x_e6, x_e7, x_e8, x_e9 : unsigned(1 downto 0) := "00";
    signal x_ta   : unsigned(7 downto 0) := (others => '0');
    signal x_tl, x_tl6, x_tl8, x_tl9 : unsigned(5 downto 0) := (others => '0');
    signal x_rd   : unsigned(4 downto 0) := (others => '0');
    signal x_cv8, x_cv9 : unsigned(1 downto 0) := "00";
    signal x_sg, x_bg : unsigned(5 downto 0) := (others => '0');
    signal x_by   : unsigned(7 downto 0) := (others => '0');
    signal x_bc   : signed(5 downto 0) := (others => '0');
    signal x_bl, x_bh : unsigned(10 downto 0) := (others => '0');
    signal x_yb, x_yb1, x_sp : unsigned(9 downto 0) := (others => '0');
    signal x_kl, x_kh : signed(8 downto 0) := (others => '0');
    signal x_cb, x_cb1 : signed(7 downto 0) := (others => '0');
    signal x_yc, x_yd : unsigned(10 downto 0) := (others => '0');
    signal x_cc, x_cd : signed(8 downto 0) := (others => '0');
    signal x_c8, x_c9 : unsigned(1 downto 0) := "00";
    signal x_tp   : unsigned(5 downto 0) := (others => '0');

    -- the processor
    signal c_on, c_is : std_logic := '0';
    signal c_ph   : unsigned(1 downto 0) := "00";
    signal c_pc, c_sp : unsigned(C_PMA downto 0) := (others => '0');
    signal c_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal c_ad, c_ra : unsigned(C_PMA - 1 downto 0);
    signal c_xr, c_sx : std_logic_vector(1 downto 0) := "00";
    signal c_in, c_m : std_logic_vector(15 downto 0) := (others => '0');
    signal c_a    : signed(16 downto 0) := (others => '0');
    signal c_qq   : unsigned(15 downto 0) := (others => '0');
    signal c_cnt  : unsigned(5 downto 0) := (others => '0');
    signal c_we, c_ow, c_ex, c_mu : std_logic := '0';
    signal s_ff   : std_logic := '0';                                -- a new field, not seen yet
    signal s_tk   : std_logic := '0';                                -- a line is over, not seen yet
    signal w_x, w_yk, w_qx, w_qy, w_wx, w_rti, w_fd, w_tk, w_wr, w_out, w_ty, w_col, w_ta, w_sa, w_fc, w_yp : std_logic;
    signal s_ta   : unsigned(7 downto 0) := (others => '0');         -- where in the tables
    signal s_fc   : unsigned(12 downto 0) := (others => '0');        -- time, 1/60 s

    -- output
    signal s_ey   : unsigned(9 downto 0) := (others => '0');         -- light, 0 .. 703
    signal s_ec   : signed(8 downto 0) := (others => '0');           -- colour, Cb of even pixels and Cr of odd ones, a quarter of the 10-bit code
    signal s_oy0, s_oy1, s_oy2, s_oyf : unsigned(9 downto 0) := (others => '0');
    signal s_oc0, s_oc1, s_oc2, s_oc3 : signed(8 downto 0) := (others => '0');
    signal s_ocf, s_oc4 : signed(9 downto 0) := (others => '0');
    signal s_out  : t_video_stream_yuv444_30b;

begin

    p_lbl2 : process(clk)
    begin
        if rising_edge(clk) then
            s_lbl2 <= registers_in(1);
            if unsigned(registers_in(1)) >= 6 then
                s_live2_n <= '1';
            elsif s_live2_n = '0' then
                case registers_in(1)(2 downto 0) is
                    when "000"  => s_lbl2 <= std_logic_vector(to_unsigned(85, 10));
                    when "001"  => s_lbl2 <= std_logic_vector(to_unsigned(256, 10));
                    when "010"  => s_lbl2 <= std_logic_vector(to_unsigned(426, 10));
                    when "011"  => s_lbl2 <= std_logic_vector(to_unsigned(597, 10));
                    when "100"  => s_lbl2 <= std_logic_vector(to_unsigned(768, 10));
                    when others => s_lbl2 <= std_logic_vector(to_unsigned(938, 10));
                end case;
            end if;
        end if;
    end process p_lbl2;

    ---------------------------------------------------------------------------
    -- Timing class (free running)
    ---------------------------------------------------------------------------
    p_tid : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            case to_integer(unsigned(s_tid)) is
                when 0 | 4      => s_vc <= "11";                                                                          -- 480
                when 8 | 12     => s_vc <= "10";                                                                          -- 576
                when 5 | 6 | 14 => s_vc <= "01";                                                                          -- 720p
                when others     => s_vc <= "00";                                                                          -- 1080
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 8 | 1 | 2 | 10 => s_il <= '1';
                when others             => s_il <= '0';
            end case;
            case to_integer(unsigned(s_tid)) is
                when 11 | 3 | 9 | 7 | 13 | 15 => s_slow <= '1';                -- 24 .. 30 fields a second
                when others                   => s_slow <= '0';
            end case;
            case to_integer(unsigned(s_tid)) is                                -- 60 x 65536 / lines a field
                when 0          => s_inc <= to_unsigned(16384, 16);
                when 4          => s_inc <= to_unsigned(8192, 16);
                when 8          => s_inc <= to_unsigned(13654, 16);
                when 12         => s_inc <= to_unsigned(6827, 16);
                when 5 | 6 | 14 => s_inc <= to_unsigned(5462, 16);
                when 1 | 2 | 10 => s_inc <= to_unsigned(7282, 16);
                when others     => s_inc <= to_unsigned(3641, 16);
            end case;
            s_720 <= '0';
            if s_vc(1) = '1' then
                s_sd <= '1'; s_vstep <= "100"; s_wm1 <= to_unsigned(719, 11);  s_we <= to_unsigned(720 + 57, 11);
                s_kw <= to_unsigned(11, 5); s_ii <= to_unsigned(6, 4);  s_ci <= "100";
            elsif s_vc(0) = '1' then
                s_sd <= '0'; s_vstep <= "011"; s_720 <= '1'; s_wm1 <= to_unsigned(1279, 11); s_we <= to_unsigned(1280 + 57, 11);
                s_kw <= to_unsigned(15, 5); s_ii <= to_unsigned(6, 4);  s_ci <= "011";
            else
                s_sd <= '0'; s_vstep <= "010"; s_wm1 <= to_unsigned(1919, 11); s_we <= to_unsigned(1920 + 57, 11);
                s_kw <= to_unsigned(23, 5); s_ii <= to_unsigned(12, 4); s_ci <= "010";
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
            s1_u  <= unsigned(data_in.v(9 downto 2));  -- the hardware carries Cr on u and Cb on v
            s1_v  <= unsigned(data_in.u(9 downto 2));
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            s2_y  <= s1_y;  s2_u <= s1_u;  s2_v <= s1_v;
            s2_hs <= s1_hs; s2_vs <= s1_vs; s2_fn <= s1_fn;
            s3_y  <= s2_y;
            s4_y  <= s3_y;
            if s_sw(4) = '1' then                      -- S11: colour is chosen two stages before light. Of a pair, Cb and Cr in turn
                s5_y <= s4_oy;
                if s_x(0) = '0' then s3_c <= std_logic_vector(s4_ov(7 downto 2)); else s3_c <= std_logic_vector(s4_ou(7 downto 2)); end if;
            else
                s5_y <= (s4_y(9 downto 6) - 1) & s4_y(5 downto 2);     -- black is 0 from here on
                if s4_y(9 downto 6) = 0 then s5_y <= (others => '0'); end if;
                if s_x(0) = '0' then
                    s3_c <= (not s2_v(9)) & std_logic_vector(s2_v(8 downto 4));
                else
                    s3_c <= (not s2_u(9)) & std_logic_vector(s2_u(8 downto 4));
                end if;
            end if;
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
            if s_fld = '1' then
                s_sw <= registers_in(6)(4 downto 0);
            end if;

            -- the pixel at t5; it runs on after the line, stops short of a second round, and starts between two lines so that the line begins with
            -- its low bits at 0 without a jump
            if g_avid = '1' and s_av(5) = '0' then
                s_x   <= (others => '0');
                s_pre <= s_pre + (not s_x(3 downto 0));
            elsif p_hs(65) = '1' and p_hs(64) = '0' then
                s_x <= "1000000" & s_pre;
            elsif s_x(10 downto 4) = 127 then
                s_x(3 downto 0) <= s_x(3 downto 0) + 1;
            else
                s_x <= s_x + 1;
            end if;
            if s_fld = '1' then
                s_ln <= "00";
            elsif s_ls = '1' then
                s_ln <= s_ln + 1;
            end if;

            -- the picture's first and last pixel at C_E
            s_c0 <= '0';
            if s_x = 57 then s_c0 <= '1'; end if;
            s_x39 <= '0';
            if s_x = 38 then s_x39 <= '1'; end if;
            s_x27 <= '0';
            if s_x = 26 then s_x27 <= '1'; end if;
            s_c1 <= '0';
            if s_x = s_we then s_c1 <= '1'; end if;
            if s_c0 = '1' then
                p_av(64) <= '1';
            elsif s_c1 = '1' then
                p_av(64) <= '0';
            end if;
            p_av(67 downto 65) <= p_av(66 downto 64);
            s_ls <= s_c1 and p_av(64);                 -- a line has left the pipe
            s_go <= '0';                               -- a little sooner: the processor needs a while to set up the next (26 clocks after the
            if s_x(5 downto 0) = 42 and s_av(5) = '0' and p_av(64) = '1' then   -- last pixel went in at 720 pixels, 42 at 1280 and 1920)
                s_go <= '1';
            end if;

            s_wp <= s_wp + 1;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Osc: two travelling waves across each other; light where both are high, their slopes as colour
    ---------------------------------------------------------------------------
    p_osc : process(clk)
        variable v_y : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            v_y  := k_fy(21 downto 12);
            o_ra <= v_y + s_fc(9 downto 0);                                   -- 1024 a wave; the height has 960
            o_rb <= s_fc(10 downto 1) - shift_left(v_y, 1);
            if g_avid = '0' then
                o_vx <= (others => '0');
            else
                o_vx <= o_vx + resize(s_vstep, 13);
            end if;
            o_pa <= o_ra + o_vx(10 downto 1);
            o_pb <= o_rb + o_vx(11 downto 2);
            o_ta <= o_pa(8 downto 1) xor (7 downto 0 => o_pa(9));
            o_tb <= o_pb(8 downto 1) xor (7 downto 0 => o_pb(9));
            o_s  <= ('0' & o_ta) + ('0' & o_tb);
            if o_s(8) = '1' then s4_oy <= '1' & o_s(7 downto 1); else s4_oy <= "00" & o_s(7 downto 2); end if;
            s4_ou <= signed(std_logic_vector'((not o_ta(7)) & (not o_ta(7)) & std_logic_vector(o_ta(6 downto 1))));
            s4_ov <= signed(std_logic_vector'((not o_tb(7)) & (not o_tb(7)) & std_logic_vector(o_tb(6 downto 1))));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The ring. Written with light at t5, colour at t3, syncs at t2; read so that light is at t57 (F9) in s_lvq.
    ---------------------------------------------------------------------------
    p_ring : process(clk)
    begin
        if rising_edge(clk) then
            r_lv(to_integer(s_wp)) <= std_logic_vector(s5_y) & s3_c & s2_vs & s2_hs;
            s_lvq <= r_lv(to_integer(s_wp - 51));
            p_hs(67 downto 55) <= p_hs(66 downto 55) & s_lvq(0);
            p_vs(67 downto 55) <= p_vs(66 downto 55) & s_lvq(1);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Cells of the room: 128 x 60 of 15 x 18 u, 8 x 8 samples each (4 lines in the interlaced SD timings), 4 + 4 of them for each sum of colour.
    -- The clock within a cell counts thirtieths of it. SD shows cells 16 .. 111; there a cell has 7 or 8 pixels: the first counts twice.
    ---------------------------------------------------------------------------
    p_cap : process(clk)
        variable v_h : unsigned(5 downto 0);
        variable v_y : unsigned(10 downto 0);
        variable v_c : signed(7 downto 0);
        variable v_f : unsigned(21 downto 0);
    begin
        if rising_edge(clk) then
            -- rows
            v_f := k_fy + s_inc;
            if s_fld = '1' then
                k_fy <= (others => '0');
                k_ln <= (others => '0');
            elsif s_ls = '1' then
                k_fy <= v_f;
                if v_f(16) /= k_fy(16) then
                    k_ln <= (others => '0');
                elsif k_ln(3) = '0' then
                    k_ln <= k_ln + 1;
                end if;
            end if;
            k_cnt <= not k_ln(3) and not (k_ln(2) and s_sd and s_il);
            k_lst <= '0';
            if k_ln = 7 or (k_ln = 3 and s_sd = '1' and s_il = '1') then k_lst <= '1'; end if;
            k_fst <= '0';
            if k_ln = 0 then k_fst <= '1'; end if;

            -- columns
            v_h := ('0' & h_h) + s_ci;
            h_e <= '0';
            if s_av(5) = '0' then
                h_h  <= (others => '0');
                h_n  <= (others => '0');
                h_col <= "00" & s_sd & "0000";
            else
                if h_n /= 15 then h_n <= h_n + 1; end if;
                if v_h >= 30 then
                    v_h := v_h + 2;                                       -- (less 30)
                    h_n   <= (others => '0');
                    h_col <= h_col + 1;
                    h_w   <= h_col(6 downto 0);
                    h_e   <= k_cnt;
                end if;
                h_h <= v_h(4 downto 0);
            end if;

            -- light: 8 pixels (every other one at 1080)
            v_y := resize(s5_y, 11);
            if h_n = 0 then
                if s_sd = '1' then h_y <= shift_left(v_y, 1); else h_y <= v_y; end if;
            elsif (s_vc = "00" and h_n(0) = '0') or (s_vc = "01" and h_n(3) = '0') or (s_sd = '1' and h_n /= 7) then
                h_y <= h_y + v_y;
            end if;
            -- colour: the first 8 pixels (SD: 6, the first two twice), Cb and Cr in turn, so two sums that change places
            v_c := resize(signed(s3_c), 8);
            if h_n(3 downto 1) = 0 then
                if s_sd = '1' then h_a1 <= shift_left(v_c, 1); else h_a1 <= v_c; end if;
                h_a0 <= h_a1;
                h_ap <= s_x(0);
            elsif h_n(3) = '0' and not (s_sd = '1' and h_n(2 downto 1) = "11") then
                h_a1 <= h_a0 + v_c;
                h_a0 <= h_a1;
                h_ap <= s_x(0);                                           -- h_a1 holds Cr
            end if;
            if h_e = '1' then
                h_yl <= h_y;
                if h_ap = '1' then h_u <= h_a0; h_v <= h_a1; else h_u <= h_a1; h_v <= h_a0; end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The sums, and what becomes of them when a cell's last line is in: four bits of light that stay while the new light is near them, a mark
    -- where they moved by two steps or more, and the colour of 4 x 4 cells. z(n) = n clocks after a cell's end.
    -- The processor reads any of the sums in the clocks between.
    ---------------------------------------------------------------------------
    p_sum : process(clk)
        variable v_a  : signed(15 downto 0);
        variable v_b  : std_logic_vector(15 downto 0);
        variable v_m  : unsigned(7 downto 0);
        variable v_t  : signed(9 downto 0);
        variable v_q  : signed(6 downto 0);
        variable v_n  : signed(3 downto 0);
    begin
        if rising_edge(clk) then
            z <= z(9 downto 1) & h_e;
            if z(3) = '1' then h_w2 <= h_w; end if;
            -- a read, and three clocks later a write
            u_v <= z(1) or z(2) or z(3) or z(7);
            u_t <= z(2) & (z(1) or z(3));                                 -- light 01, Cb 10, Cr 11, movement 00
            if z(3) = '1' then u_t <= "11"; end if;
            u_n <= k_fst and not k_fy(16) and not k_fy(17) and not h_w(0) and not h_w(1);
            if z(1) = '1' then
                u_a <= '0' & h_w;
                u_n <= k_fst;
            elsif z(2) = '1' then
                u_a <= "100" & h_w(6 downto 2);
            elsif z(3) = '1' then
                u_a <= "101" & h_w(6 downto 2);
            elsif z(7) = '1' then
                u_a <= "110" & k_fy(19) & h_w2(6 downto 3);
                u_n <= not k_fy(16) and not k_fy(17) and not k_fy(18) and not h_w2(0) and not h_w2(1) and not h_w2(2);
                u_v <= k_lst;
            else
                u_a <= s_sa;
            end if;
            u_cp  <= not (z(1) or z(2) or z(3) or z(7));
            u_v1  <= u_v;  u_t1 <= u_t;  u_n1 <= u_n;  u_a1 <= u_a;  u_cp1 <= u_cp;
            u_v2  <= u_v1; u_t2 <= u_t1; u_n2 <= u_n1; u_a2 <= u_a1; u_cp2 <= u_cp1;
            u_q   <= s_suq;
            if u_cp2 = '1' then u_q2 <= u_q; end if;
            case u_t2 is
                when "01"   => v_a := signed(resize(h_yl, 16));
                when "10"   => v_a := resize(h_u, 16);
                when "11"   => v_a := resize(h_v, 16);
                when others => v_a := signed(resize(z_co(3 downto 1), 10) & "00000" & z_mv);
            end case;
            v_b  := u_q and (15 downto 0 => not u_n2);
            u_wd <= std_logic_vector(signed(v_b) + v_a);
            u_wa <= u_a2;
            u_we <= u_v2;
            if u_we = '1' then
                r_su(to_integer(u_wa)) <= u_wd;
            end if;
            s_suq <= r_su(to_integer(u_a));

            -- z(5): the light's sum. (mean - 16) x 1.25, in steps of 16 with a fixed grain of half a step
            if s_sd = '1' and s_il = '1' then v_m := unsigned(u_wd(12 downto 5)); else v_m := unsigned(u_wd(13 downto 6)); end if;
            z_t1 <= signed(resize(v_m, 10)) - 16;
            z_t2 <= z_t1 + shift_right(z_t1, 2) + signed(resize(unsigned'((h_w2(0) xor k_fy(16)) & h_w2(0) & "10"), 10));
            if z_t2(9) = '1' then
                z_n <= "0000";
            elsif z_t2(8) = '1' then
                z_n <= "1111";
            else
                z_n <= unsigned(z_t2(7 downto 4));
            end if;
            z_d <= z_t2 - signed(resize(z_old & "0000", 10));
            v_t := z_d + 4;
            if z(8) = '1' then
                if v_t(9 downto 3) = 0 or v_t(9 downto 3) = 1 or v_t(9 downto 3) = 2 then      -- -4 .. 19: it stays
                    z_co <= z_old1;
                else
                    z_co <= z_n;
                end if;
                z_mv <= '0';
                if v_t(9 downto 5) /= "11111" and v_t(9 downto 5) /= "00000" and v_t(9 downto 4) /= "000010" then   -- two steps or more: it moved
                    z_mv <= not (h_w2(0) and h_w2(1) and h_w2(2));
                end if;
            end if;
            if k_fy(16) = '1' then z_old <= unsigned(s_rmoq); else z_old <= unsigned(s_rmeq); end if;
            z_old1 <= z_old;
            r_we <= z(9) and k_lst;
            r_wa <= std_logic_vector(k_fy(21 downto 17)) & (std_logic_vector(h_w2) xor (6 downto 0 => not s_sw(1)));
            r_wo <= k_fy(16);

            -- z(6), z(7): the sums of colour
            if s_sd = '1' and s_il = '1' then v_q := signed(u_wd(14 downto 8)) + 1; else v_q := signed(u_wd(15 downto 9)) + 1; end if;
            v_n := v_q(4 downto 1);
            if v_q(6 downto 4) /= "000" and v_q(6 downto 4) /= "111" then v_n := v_q(6) & (2 downto 0 => not v_q(6)); end if;
            if z(6) = '1' then z_cu <= std_logic_vector(v_n); end if;
            z_cwd <= z_cu & std_logic_vector(v_n);
            z_cwe <= z(7) and k_lst and k_fy(16) and k_fy(17) and h_w2(0) and h_w2(1);
            z_cwa <= std_logic_vector(k_fy(21 downto 18)) & (std_logic_vector(h_w2(6 downto 2)) xor (4 downto 0 => not s_sw(1)));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Where the pixel is in the iris's own coordinates, once every 16 pixels, and its angle and distance: a CORDIC of 14 turns, one a clock.
    -- The processor sets qx and qy between two lines; qy stays. s_ep = 0: the point goes in; 15: s_an and s_r1 get the answer.
    ---------------------------------------------------------------------------
    p_cor : process(clk)
        variable v_sh : signed(16 downto 0);
        variable v_b  : unsigned(9 downto 0);
        variable v_n  : std_logic;
        variable v_sx : signed(15 downto 0);
        variable v_sy : signed(17 downto 0);
    begin
        if rising_edge(clk) then
            if w_qx = '1' then
                q_x <= c_a(15 downto 0) & "00000";
            elsif s_ep = 15 and s_av(5) = '1' then
                q_x <= q_x + f_s(s_qsx);
            end if;
            if w_qy = '1' then
                q_y <= c_a(15 downto 0) & "00000";
            end if;

            -- one pair of adders: the sign of a_y says which way both turn; the first clock brings the point, mirrored where x < 0
            case s_ep is
                when "0001" => v_sh := a_y;
                when "0010" => v_sh := shift_right(a_y, 2);
                when "0011" => v_sh := shift_right(a_y, 4);
                when "0100" => v_sh := shift_right(a_y, 6);
                when "0101" => v_sh := shift_right(a_y, 8);
                when "0110" => v_sh := shift_right(a_y, 10);
                when others => v_sh := (others => '0');
            end case;
            v_n  := a_y(16);
            v_sx := (signed(a_x) & '1') + ((v_sh(14 downto 0) xor (14 downto 0 => v_n)) & v_n);
            v_sy := (a_y & '1') + ((f_s(a_x) xor (15 downto 0 => not v_n)) & not v_n);
            if s_ep = 0 then
                a_x  <= unsigned(q_x(19 downto 5) xor (14 downto 0 => q_x(20)));
                a_y  <= resize(q_y(20 downto 5) xor (15 downto 0 => q_x(20)), 17);
                a_sx <= q_x(20);
            else
                a_x <= unsigned(v_sx(15 downto 1));
                a_y <= v_sy(16 downto 1) & '0';
            end if;
            a_s <= a_s(12 downto 0) & not a_y(16);

            -- the distance: 0 .. 4064 = 0 .. 2 iris radii (not quite, at either end: the straight lines overshoot a little); the angle: the first four turns from a list, the rest are nearly straight
            v_b := unsigned(a_s(9 downto 0));
            if s_ep = 15 then
                if a_x(14) = '1' or a_x(13 downto 7) = "1111111" then
                    s_r1 <= "111111100000";
                elsif a_x(13 downto 6) = 0 then
                    s_r1 <= "000000010000";
                else
                    s_r1 <= a_x(13 downto 2);
                end if;
                s_an <= unsigned(f_t4(a_s(13 downto 10)) + signed'(a_sx & "0000000000000")) + shift_right(v_b, 1) + shift_right(v_b, 3) + shift_right(v_b, 6);
            end if;
        end if;
    end process;
    s_ep <= s_x(3 downto 0);

    ---------------------------------------------------------------------------
    -- Four looks at tables along the angle for each of those points, each between two entries: two waves that bend the fibres (one runs with
    -- the radius, the finer one against it), the pupil's outline, its steepness. The processor writes the outline.
    -- l_w1 also brings the multiplier its other numbers: qx and qy in turn for the room, the way to the pupil's edge.
    ---------------------------------------------------------------------------
    p_look : process(clk)
    begin
        if rising_edge(clk) then
            if s_ep = 0 then
                l_ad <= s_an + a_x(14 downto 2);                               -- (the distance as it is, s_r1 stops at 4064)
            elsif s_ep = 1 then
                l_ad <= s_an - ('0' & s_r1 & '0');
                l_f1 <= l_ad(6 downto 1);
            end if;
            case s_ep is
                when "0001" => l_wa <= '0' & l_ad(13 downto 7);
                when "0011" => l_wa <= '0' & l_ad(11 downto 5);
                when "0101" => l_wa <= "10" & s_an(13 downto 8);
                when "0111" => l_wa <= "11" & s_an(13 downto 8);
                when others =>
                    if s_ep(0) = '0' then
                        l_wa(5 downto 0) <= l_wa(5 downto 0) + 1;
                        if l_wa(7) = '0' and l_wa(5 downto 0) = 63 then l_wa(6) <= not l_wa(6); end if;
                    end if;
            end case;
            if w_out = '1' then
                r_w(to_integer(s_ta(7 downto 0))) <= std_logic_vector(c_a(15 downto 0));
            end if;
            s_wq <= r_w(to_integer(l_wa));
            if s_ep = 0 then
                if s_x(4) = '0' then l_w1 <= q_x(20 downto 7); else l_w1 <= q_y(20 downto 7); end if;
            elsif s_ep(3) = '1' then
                l_w1 <= resize(l_dr, 14);
                if s_ep(2) = '0' then l_w1 <= resize(signed(s_wq(11 downto 0)), 14); end if;
            else
                l_w1 <= resize(signed(s_wq(11 downto 0)), 14);
            end if;
            l_w2 <= l_w1;
            if s_ep = 0 or s_ep = 14 then l_w2 <= (others => '0'); end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- One multiplier, half of it a clock: s_m = base + a x b / 64, four clocks after its numbers were set at s_ep =
    --   1 room   5 first wave   7 second wave   9 outline   11 steepness   15 distance to the pupil
    ---------------------------------------------------------------------------
    p_mul : process(clk)
    begin
        if rising_edge(clk) then
            if s_ep(0) = '1' then
                m_a <= l_w1 - l_w2;
                m_q <= l_w2;
                case s_ep(3 downto 1) is
                    when "000"  =>
                        if s_x(4) = '0' then m_b <= '1' & not s_r1(11 downto 7); else m_b <= "10" & not s_r1(11 downto 8); end if;
                    when "010"  => m_b <= l_f1;
                    when "011"  => m_b <= l_ad(4 downto 0) & '0';
                    when "111"  => m_b <= unsigned(s_m(5 downto 0));
                    when others => m_b <= s_an(7 downto 2);
                end case;
                m_p <= f_mul(m_a, m_b(5 downto 3));
                s_m <= m_q + resize(shift_right(m_p, 6), 14);
            else
                m_p <= f_mul(m_a, m_b(2 downto 0));
                s_m <= s_m + resize(shift_right(m_p, 3), 14);
            end if;
            if s_ep = 9 then
                l_aw <= s_an + unsigned(s_m);
            end if;
            if s_ep = 13 then
                l_dr <= resize(f_s(s_r1) - s_m, 13);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Straight lines between the points, for every pixel: the bent angle at F0, the radius at F4, the distance to the pupil at F8, and a slope
    -- of light across the iris
    ---------------------------------------------------------------------------
    p_run : process(clk)
        variable v_a : signed(13 downto 0);
        variable v_g : signed(8 downto 0);
    begin
        if rising_edge(clk) then
            if s_ep = 11 then
                v_a   := signed(l_aw) + (shift_right(s_m, 2) and (13 downto 0 => not s_r1(11)));      -- (in the white the veins follow the slow wave only)
                n_aws <= v_a - signed(n_aw(17 downto 4));
            end if;
            if s_ep = 15 then
                n_rs  <= resize(f_s(s_r1), 14) - f_s(n_r(16 downto 4));      -- (one bit more: it overshoots where a line begins far from where the last one ended)
            end if;
            if s_ep = 3 then
                n_ps  <= s_m - resize(n_p(16 downto 4), 14);
            end if;
            if s_ep = 7 then
                v_g   := resize(q_x(20 downto 13), 9) + resize(q_y(20 downto 12), 9);
                n_gs  <= v_g - n_g(12 downto 4);
            end if;
            if s_ep /= 11 or p_av(64) = '1' then                           -- (it waits there before the line, or its last step would be left out of the next difference)
                n_aw <= n_aw + unsigned(resize(n_aws, 18));
            end if;
            n_r  <= unsigned(signed(n_r) + resize(n_rs, 17));
            n_p  <= n_p + resize(n_ps, 17);
            n_g  <= n_g + resize(n_gs, 13);
        end if;
    end process;

    -- light over the radius (F5, in F7): 128 places from 0.5 to 1, 64 more to 1.5, 64 others there for S10 = Black Eye
    p_rad : process(clk)
    begin
        if rising_edge(clk) then
            if n_r(15) = '0' then
                l_ra <= '0' & (n_r(13 downto 7) and (6 downto 0 => n_r(14)));
            else
                l_ra <= '1' & s_sw(3) & (n_r(13 downto 8) or (5 downto 0 => n_r(14)));
            end if;
            s_rdq <= r_rd(to_integer(l_ra));
            l_v1  <= signed(s_rdq(10 downto 0));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The fibres: 1,024 round, 4 rows from 0.25 to 1 of the radius. Even and odd places and rows lie in RAMs of their own, so all four
    -- neighbours come at once; which is left and which is right decides how the fraction counts. Light in LU at F7.
    ---------------------------------------------------------------------------
    p_fib : process(clk)
        variable v_k : unsigned(9 downto 0);
        variable v_h : signed(8 downto 0);
        variable v_t : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            -- F1
            v_k   := n_aw(17 downto 8);
            i_e   <= v_k(9 downto 1) + resize(v_k(0 downto 0), 9);
            i_o   <= v_k(9 downto 1);
            i_f1  <= n_aw(7 downto 4) xor (3 downto 0 => v_k(0));
            i_p0  <= n_r(14);
            i_p1  <= n_r(14) and n_r(13);
            -- F2, F3
            s_f00 <= r_f00(to_integer(i_p0 & i_e));
            s_f01 <= r_f01(to_integer(i_p1 & i_e));
            s_f10 <= r_f10(to_integer(i_p0 & i_o));
            s_f11 <= r_f11(to_integer(i_p1 & i_o));
            i_a0  <= unsigned(s_f00); i_a1 <= unsigned(s_f01);
            i_b0  <= unsigned(s_f10); i_b1 <= unsigned(s_f11);
            i_f2  <= i_f1; i_f3 <= i_f2; i_f4 <= i_f3;
            i_g5  <= n_r(12 downto 9) xor (3 downto 0 => not n_r(13));       -- F5
            i_g6  <= i_g5;
            -- F4 .. F7
            i_d0  <= f_s(i_b0) - f_s(i_a0);
            i_d1  <= f_s(i_b1) - f_s(i_a1);
            i_c0  <= i_a0; i_c1 <= i_a1;
            v_h   := signed('0' & i_c0 & "1000") + f_mul(i_d0, i_f4);
            i_h0  <= unsigned(v_h(7 downto 0));
            v_h   := signed('0' & i_c1 & "1000") + f_mul(i_d1, i_f4);
            i_h1  <= unsigned(v_h(7 downto 0));
            i_dh  <= f_s(i_h1) - f_s(i_h0);
            i_h2  <= i_h0;
            v_t   := signed('0' & i_h2 & "1000") + f_mul(i_dh, i_g6);
            i_tx  <= unsigned(v_t(11 downto 4));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Veins: lines at 13 bent angles, and 29 finer ones (in turn, as a chessboard); wider away from the iris. s_vw = Nerves.
    ---------------------------------------------------------------------------
    p_vein : process(clk)
        variable v_p : unsigned(18 downto 0);
        variable v_d : unsigned(12 downto 0);
        variable v_s : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            -- F1 .. F3
            e_a3  <= resize(n_aw(17 downto 4), 16) + shift_left(resize(n_aw(17 downto 4), 16), 1);
            e_aw  <= n_aw(17 downto 4);
            if s_x(0) = s_ln(0) then v_p := '0' & e_aw & "0000"; else v_p := e_aw & "00000"; end if;
            e_ph  <= v_p - e_a3;
            v_d   := e_ph(12 downto 0) xor (12 downto 0 => not e_ph(13));
            if v_d(12 downto 9) /= "0000" then e_f <= (others => '1'); else e_f <= v_d(8 downto 2); end if;
            e_h   <= e_ph(14) & (e_ph(15) xor e_ph(17)) & (e_ph(16) xor e_ph(14) xor e_ph(18));
            -- F4, F5
            e_vd  <= f_umul(e_f, n_r(15 downto 10));
            v_s   := resize(f_s(n_r(15 downto 10)), 14) - f_s('1' & e_h & '0') - 20;
            if v_s(13) = '1' then e_w <= (others => '0'); else e_w <= unsigned(v_s(4 downto 0)); end if;
            e_ww  <= f_umul(e_w, s_vw);
            e_vd1 <= e_vd;
            -- F6
            e_s   <= resize(f_s(e_ww & "000"), 14) - resize(f_s(e_vd1), 14);
            -- F7
            if e_s(13) = '1' then
                e_c <= "000";
            elsif e_s(12 downto 10) /= "000" then
                e_c <= "111";
            else
                e_c <= unsigned(e_s(9 downto 7));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The lids. At every knot: du = how far below the upper lid's edge, dl = how far above the lower one's (1/8 u), du over the lid's width
    -- (skin: 1504 = the crease), the shade under the lids; then straight to the next knot. d_n = the clock within a knot (24, 16, 12 of them).
    -- One 15 x 5 multiplier, twice for each. du is ready after clock 5, dl after 7, iv after 9.
    -- The lid table's free clocks belong to the painter.
    ---------------------------------------------------------------------------
    p_lid : process(clk)
        variable v_a  : signed(15 downto 0);
        variable v_b  : signed(15 downto 0);
        variable v_u  : unsigned(7 downto 0);
        variable v_d  : unsigned(4 downto 0);
        variable v_t  : signed(15 downto 0);
        variable v_c  : signed(18 downto 0);
        variable v_e  : signed(15 downto 0);
    begin
        if rising_edge(clk) then
            -- the knots' clock: free between two lines, where the first knot is worked out again and again; its run begins with the line
            if s_x39 = '1' then
                d_n   <= (others => '0');
                d_run <= '1';
            elsif d_n = s_kw then
                d_n   <= (others => '0');
            else
                d_n   <= d_n + 1;
            end if;
            if w_yk = '1' then
                d_run <= '0';
                d_kk  <= "000" & s_sd & "0" & s_sd & '0';                                -- knot 0, or 10
                d_yk  <= c_a(15 downto 1);
            elsif (s_x39 = '1' or (d_n = s_kw and d_run = '1')) and d_kk(6 downto 4) /= "101" then
                d_kk  <= d_kk + 1;
            end if;

            -- addresses: lid heights, crease and shade, the two shades by distance; the painter's
            v_u := unsigned(d_ac(11 downto 4));
            if d_ac(15) = '1' then
                v_u := (others => '0');
            elsif d_ac(14 downto 12) /= "000" or v_u > 159 then
                v_u := to_unsigned(159, 8);
            end if;
            if v_u >= 80 then v_u := v_u + 48; end if;
            v_d := unsigned(d_ac(9 downto 5));
            if d_ac(15) = '1' then
                v_d := (others => '0');
            elsif d_ac(14 downto 10) /= "00000" then
                v_d := (others => '1');
            end if;
            d_pu <= '0'; d_pl <= '0';
            case to_integer(d_n) is
                when 0      => d_ka <= '0' & d_kk;
                when 2      => d_ka <= '1' & d_kk;
                when 4      => d_ka <= f_th(d_kk);
                when 6      => d_ka <= v_u;
                when 8      => d_ka <= "1111" & v_d(4 downto 1); d_hf <= v_d(0);
                when 1 | 3 | 5 => null;
                when 7      => d_ka <= '0' & t_kn; d_pu <= '1';
                when 9      => d_ka <= '1' & t_kn; d_pl <= '1';
                when others => d_ka <= d_n(0) & t_kn; d_pu <= not d_n(0); d_pl <= d_n(0);
            end case;
            s_kq  <= r_k(to_integer(d_ka));
            d_pu1 <= d_pu; d_pl1 <= d_pl;
            if d_pu1 = '1' then t_lu <= unsigned(s_kq(15 downto 7)); end if;
            if d_pl1 = '1' then t_ll <= unsigned(s_kq(15 downto 7)); end if;

            -- the multiplier
            d_m1 <= '0';
            d_lo <= d_n(0);
            case to_integer(d_n) is
                when 2 | 3  => d_a <= resize(s_hu, 15); d_m1 <= '1';
                when 4 | 5  => d_a <= resize(f_s(s_hl), 15); d_m1 <= '1';
                when 6      => d_a <= d_ac(14 downto 0); d_m1 <= '1';
                when 7      => d_m1 <= '1';
                when others => null;
            end case;
            if d_n(2 downto 1) = "11" then
                if d_n(0) = '0' then d_b <= "00" & unsigned(s_kq(15 downto 13)); else d_b <= unsigned(s_kq(12 downto 8)); end if;
            else
                if d_n(0) = '0' then d_b <= unsigned(s_kq(15 downto 11)); else d_b <= unsigned(s_kq(10 downto 6)); end if;
            end if;
            d_p  <= f_mul(d_a, d_b);
            d_m2 <= d_m1; d_lo2 <= d_lo;
            d_g1 <= d_n(2 downto 1); d_g2 <= d_g1;
            if d_lo2 = '1' then
                v_a := d_ac;
                v_b := resize(shift_right(d_p, 8), 16);
            else
                case d_g2 is
                    when "01"   => v_a := resize(d_yk, 16);
                    when "10"   => v_a := not resize(d_yk, 16);
                    when others => v_a := (others => '0');
                end case;
                v_b := resize(shift_right(d_p, 3), 16);
            end if;
            if d_m2 = '1' then
                d_ac <= v_a + v_b;
            end if;

            -- shade
            if d_n = 8 then
                d_st <= resize(unsigned(s_kq(5 downto 0)) & '0', 9) + unsigned(d_cc);
            elsif d_n = 10 then
                if d_hf = '0' then d_st <= d_st + unsigned(s_kq(15 downto 8)); else d_st <= d_st + unsigned(s_kq(7 downto 0)); end if;
            end if;
            if d_n = 6 then d_cc <= s_kq(7 downto 0); end if;

            -- straight to the next knot: the difference x 10, 16, 20 / 256 a pixel. After knot 80 it goes on as it was
            v_t := d_ac;
            if d_n = 11 then v_t := signed(resize(d_st, 16)); end if;
            case to_integer(d_n) is
                when 8      => d_df <= v_t - resize(d_l(17 downto 4), 16);
                when 10     => d_df <= v_t - resize(d_i(18 downto 4), 16);
                when others => d_df <= v_t - signed(resize(d_s(12 downto 4), 16));
            end case;
            v_c := resize(d_df & "00", 19) + (resize(d_df, 19) and (18 downto 0 => not s_720));
            if s_vc = "00" then v_e := v_c(18 downto 3); else v_e := v_c(17 downto 2); end if;
            d_o <= '0' & d_n;
            d_ho <= '0';
            if d_kk(6 downto 4) = "101" then d_ho <= '1'; end if;
            if d_ho = '0' then
                if d_o = 8  then d_ls <= v_e; end if;
                if d_o = 10 then d_is <= v_e; end if;
                if d_o = 11 then d_ss <= v_e(11 downto 0); end if;
            end if;
            d_l <= d_l + resize(d_ls, 18);
            d_i <= d_i + resize(d_is, 19);
            d_s <= unsigned(signed(d_s) + resize(d_ss, 13));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Lashes, painted a line at a time. Two strokes at every knot: one of the first row, then one of the second, or of the lower lid's where
    -- the line lies below it. The height over the lid says where on the stroke the line is; root, lean, curl and width give the span.
    -- One 10 x 9 multiplier, a stroke every 7 clocks (13 at 1080), k_(n) = n clocks after its start; the numbers go in at
    --   k_(0) the lid's height   6 height / length (v)   9 place on the stroke, 128 = its tip (t)   11 lean   12 t x t   15 curl   17 width
    -- and come out three clocks later. Knots 40 .. 79 are painted for the line about to be drawn, then 0 .. 39 for the one after it: so the
    -- strokes, which lean outward, are always behind the beam or well before it. Before a field all knots are painted for its first line, and in
    -- that line 0 .. 39 for the second. Lengths in half pixels, places in quarters.
    -- Upper lid open: strokes stand up from it, and mirrored in the eye below it; nearly shut (s_hang): they hang down.
    ---------------------------------------------------------------------------
    p_pai : process(clk)
        variable v_p  : signed(12 downto 0);
        variable v_d  : signed(12 downto 0);
        variable v_c  : signed(14 downto 0);
        variable v_x  : unsigned(9 downto 0);
        variable v_g  : unsigned(7 downto 0);
        variable v_o  : signed(14 downto 0);
        variable v_u  : signed(6 downto 0);
        variable v_go : std_logic;
    begin
        if rising_edge(clk) then
            t_k  <= t_k(19 downto 0) & '0';
            v_go := '0';
            t_s2 <= '0';
            if s_x = 256 and s_av(5) = '1' then
                t_s2 <= t_fs;
            end if;
            if s_ls = '1' or w_yp = '1' or t_s2 = '1' then
                t_on <= '1';
                t_ab <= '0';
                t_dy <= "10";
                t_sl <= (others => '0');
                t_kl <= to_unsigned(40, 7);
                t_kn <= to_unsigned(40, 7);
                t_k3 <= "01";
                if t_s2 = '1' then
                    t_kl <= s_sl;
                    t_kn <= s_sl;
                    t_k3 <= '0' & s_sd;
                end if;
            elsif t_sl = s_ii then
                t_sl <= (others => '0');
                if t_dy /= 0 then
                    t_dy <= t_dy - 1;
                else
                    v_go := t_on;
                end if;
            else
                t_sl <= t_sl + 1;
            end if;
            -- the next stroke starts. The lid table is read for the upper lid's next knot (t_kl), the lower lid's (t_kn)
            if v_go = '1' then
                t_k(0) <= '1';
                t_ab   <= not t_ab;
                t_kq   <= t_kn;
                t_kc   <= t_k3;
                if t_ab = '0' then
                    if t_kl = s_kr then t_kl <= s_sl; else t_kl <= t_kl + 1; end if;
                else
                    if t_kn = s_kr then t_kn <= s_sl; t_wr <= not t_fs; else t_kn <= t_kn + 1; end if;
                    if t_kn = s_kr then
                        if s_sd = '1' then t_k3 <= "01"; else t_k3 <= "00"; end if;
                    elsif t_k3 = 2 then
                        t_k3 <= "00";
                    else
                        t_k3 <= t_k3 + 1;
                    end if;
                    if t_kn = 39 then t_on <= '0'; end if;
                end if;
            end if;

            -- where the line is, in half pixels and sixteenths
            if w_yp = '1' then
                t_y  <= c_a(15 downto 0);
                t_wr <= '0';
                t_fs <= '1';
            elsif (t_k(4) = '1' and t_wr = '1') or t_s2 = '1' then
                t_y  <= t_y + f_s(s_ydy);
                t_wr <= '0';
                t_fs <= '0';
            end if;

            -- its distance from the lid's edge at the knot, positive below
            v_p := signed("00" & s_pp(18 downto 8));
            if t_ab = '1' and s_hup(10) = '0' then
                v_d := resize(t_y(15 downto 4), 13) + v_p;
            else
                v_d := resize(t_y(15 downto 4), 13) - v_p;
            end if;
            if t_k(3) = '1' then t_d <= v_d; end if;
            v_x := unsigned(t_d(9 downto 0)) xor (9 downto 0 => t_d(12));
            if (t_d(11) /= t_d(12)) or (t_d(10) /= t_d(12)) then v_x := (others => '1'); end if;
            v_go := '0';                                                   -- within 8 pixels of the edge a stroke is both, foot and mirror image
            if t_d(11 downto 4) = (7 downto 0 => t_d(12)) then v_go := '1'; end if;
            if t_k(5) = '1' then
                if t_ab = '1' then                                          -- (it has turned over since the stroke began)
                    t_h  <= v_x;
                    t_lw <= '0';
                    t_mi <= not s_hang and (v_go or not t_d(12));
                    t_ml <= s_hang or v_go or t_d(12);
                    t_va <= not (t_d(12) and s_hang) and not (v_x(9) and (s_vc(1) or s_vc(0)));
                elsif t_d(12) = '0' and v_x >= s_yl0 then
                    t_h  <= v_x;
                    t_lw <= '1';
                    t_mi <= '0';
                    t_ml <= '1';
                    t_va <= not (v_x(9) and (s_vc(1) or s_vc(0)));
                end if;
            end if;

            -- its record
            if t_k(6) = '1' then
                if t_lw = '1' then t_ra <= f_th(t_kq); else t_ra <= not t_ab & t_kq; end if;
                t_kh <= t_kq;
                t_kd <= t_kc;
                t_l1 <= t_lw;
            end if;
            s_lrq <= r_lr(to_integer(t_ra));
            if t_k(8) = '1' then t_rc <= s_lrq; end if;
            v_x := t_kh & unsigned(t_rc(15 downto 13));
            if s_vc = "00" then
                t_xb <= signed(resize(v_x & "000", 14)) + signed(resize(v_x & "00", 14));
            elsif s_sd = '1' then
                t_xb <= signed(resize(v_x & "00", 14)) + signed(resize(v_x & '0', 14));
            else
                t_xb <= signed(resize(v_x & "000", 14));
            end if;
            -- curl: the tips of three neighbours lean together, all a little inward; the lower ones outward
            v_u := signed("00" & t_kh(6 downto 2)) + signed("00" & (t_kd and (1 downto 0 => not t_l1)) & unsigned(t_rc(15 downto 13)));
            if t_l1 = '1' then t_u <= v_u - 14; else t_u <= v_u - 22; end if;
            t_l2 <= t_l1;
            t_un <= t_u(6) xor not t_l2;
            if s_vc = "01" then
                t_cb <= unsigned(t_u(5 downto 0) xor (5 downto 0 => t_u(6))) + shift_right(unsigned(t_u(5 downto 0) xor (5 downto 0 => t_u(6))), 2);
            else
                t_cb <= unsigned(t_u(5 downto 0) xor (5 downto 0 => t_u(6)));
            end if;

            -- the multiplier's numbers
            if t_k(6) = '1' and s_vc /= "00" then                          -- (below 1080 lines twice the height by half the number: room for short lashes)
                t_ma <= t_h(8 downto 0) & '0';
            elsif t_k(6) = '1' or t_k(11) = '1' then
                t_ma <= t_h;
            elsif t_k(17) = '1' then
                t_ma <= "000" & t_g;
            elsif t_k(9) = '1' or t_k(12) = '1' or t_k(15) = '1' then
                if t_k(9) = '1' then t_ma <= s_pp(18 downto 9); else t_ma <= "000" & s_pt(6 downto 0); end if;
            elsif t_ab = '1' then
                t_ma <= unsigned(s_hup(9 downto 0)) xor (9 downto 0 => s_hup(10));
            else
                t_ma <= s_hlp;
            end if;
            if t_k(6) = '1' then
                if t_lw = '1' then t_mb <= s_ill; else t_mb <= s_ilu; end if;
            elsif t_k(9) = '1' then
                t_mb <= "0000" & unsigned(t_rc(12 downto 8));
            elsif t_k(11) = '1' then
                t_mb <= "0000" & unsigned(t_rc(6 downto 2));
            elsif t_k(12) = '1' then
                t_mb <= "00" & s_pt(6 downto 0);
            elsif t_k(15) = '1' then
                t_mb <= "000" & t_cb;
            elsif t_k(17) = '1' then
                t_mb <= "000" & t_wd;
            elsif t_ab = '1' then
                t_mb <= t_lu;
            else
                t_mb <= t_ll;
            end if;
            t_pl <= f_umul(t_ma, t_mb(3 downto 0));
            t_ph <= f_umul(t_ma, t_mb(8 downto 4));
            s_pp <= resize(t_pl, 19) + (t_ph & "0000");

            -- t (its tip is 128), t x t, how much of the width is left
            if t_k(12) = '1' then
                t_t  <= s_pt(6 downto 0);
                t_v1 <= t_va;
                t_m1 <= t_mi;
                t_l3 <= t_ml;
                if s_pp(14 downto 10) /= "00000" or t_rc(12 downto 8) = "11111" then t_v1 <= '0'; end if;
            end if;
            v_g  := ('0' & t_t) + s_pt(6 downto 0);
            if t_k(15) = '1' then
                t_g  <= not v_g(7 downto 1);
            end if;
            if t_k(15) = '1' then                                          -- (the next stroke's record comes)
                t_wc <= unsigned(t_rc(1 downto 0));
                t_us <= t_un;
                t_v2 <= t_v1;
                t_m2 <= t_m1;
                t_l4 <= t_l3;
            end if;
            case to_integer(unsigned(s_vc) & t_wc) is                           -- half widths 3.5, 5.2, 7.5, 11 u in quarters of a pixel
                when 0      => t_wd <= to_unsigned(14, 6);
                when 1      => t_wd <= to_unsigned(21, 6);
                when 2      => t_wd <= to_unsigned(30, 6);
                when 3      => t_wd <= to_unsigned(44, 6);
                when 4      => t_wd <= to_unsigned(9, 6);
                when 5      => t_wd <= to_unsigned(14, 6);
                when 6      => t_wd <= to_unsigned(20, 6);
                when 7      => t_wd <= to_unsigned(29, 6);
                when 8 | 12 => t_wd <= to_unsigned(7, 6);
                when 9 | 13 => t_wd <= to_unsigned(10, 6);
                when 10| 14 => t_wd <= to_unsigned(15, 6);
                when others => t_wd <= to_unsigned(22, 6);
            end case;

            -- the span: root and lean, then curl, then half the width to either side
            if t_k(14) = '1' then
                v_c := resize(t_xb, 15);
                v_o := signed("000" & s_pp(14 downto 3));
                v_go := t_rc(7);
            else
                v_c := resize(t_x, 15);
                if s_vc = "00" then v_o := signed(resize(s_pp(12 downto 3), 15)); else v_o := signed(resize(s_pp(12 downto 4), 15)); end if;
                v_go := t_us;
            end if;
            if t_k(14) = '1' or t_k(18) = '1' then
                if v_go = '1' then v_c := v_c - v_o; else v_c := v_c + v_o; end if;
                t_x <= v_c(13 downto 0);
            end if;
            t_nw <= t_k(20) and t_v2;
            if t_k(20) = '1' then
                t_lf <= t_x + signed(not ("00000000" & s_pp(12 downto 7)));  -- (one more to the left)
                v_c  := (t_x & '1') + signed("00000000" & s_pp(12 downto 7) & '1');
                t_rt <= v_c(14 downto 1);
                t_mm <= t_m2;
                t_l5 <= t_l4;
            end if;
        end if;
    end process;
    s_pt <= s_pp(9 downto 3) when t_k(12) = '1' else s_pp(13 downto 7);

    ---------------------------------------------------------------------------
    -- The spans go into the line's memory: four pixels a word, for each three quarters of its width for the strokes and one bit for their
    -- mirror image. Read, mark, write; every fourth clock belongs to the beam, which takes a word and leaves it empty. Between two fields all
    -- of it is emptied.
    ---------------------------------------------------------------------------
    p_wri : process(clk)
        variable v_l : std_logic;
    begin
        if rising_edge(clk) then
            -- the beam's words
            if s_fld = '1' then
                b_z <= '1';
            elsif w_yp = '1' then
                b_z <= '0';
            end if;
            if s_x27 = '1' then
                b_on <= '1';
            elsif s_ls = '1' then
                b_on <= '0';
            end if;
            if s_x27 = '1' and b_z = '0' then
                b_w <= (8 downto 5 => not s_sd) & "11" & not s_sd & s_sd & '0';        -- four words before the line's first, which is 0, or 30 in SD
            elsif s_x(1 downto 0) = 3 then
                b_w <= b_w + 1;
            end if;

            -- a span waits in t_lf, t_rt until the one before is done
            if t_nw = '1' then
                y_w <= '1';
            end if;
            v_l := '0';
            y_r <= '0'; y_c <= '0';
            if s_x(1 downto 0) = 3 then
                y_a <= b_w;
                y_c <= b_on or b_z;
            elsif y_go = '1' then
                y_a <= unsigned(y_n(8 downto 0));
                y_r <= not y_n(9);
                y_s <= y_ns and (3 downto 0 => y_f);
                if y_n = y_e then y_t <= y_ne; v_l := '1'; else y_t <= "1111"; end if;
                y_n <= y_n + 1;
                y_f <= '0';
            end if;
            if v_l = '1' then
                y_go <= '0';
                y_id <= '1';
            else
                y_id <= '0';
            end if;
            if y_go = '0' and y_id = '0' and (y_w = '1' or t_nw = '1') then
                y_go <= '1';
                y_w  <= '0';
                y_f  <= '1';
                y_n  <= t_lf(13 downto 4);  y_ns <= unsigned(t_lf(3 downto 0));
                y_e  <= t_rt(13 downto 4);  y_ne <= unsigned(t_rt(3 downto 0));
                y_m  <= t_mm;
                y_l  <= t_l5;
            end if;

            -- one clock on: the word; which of its 16 bits lie in the span
            y_a1 <= y_a; y_r1 <= y_r; y_c1 <= y_c;
            for i in 0 to 15 loop
                y_ge(i) <= '0';
                if i >= to_integer(y_s) then y_ge(i) <= '1'; end if;
                y_le(i) <= '0';
                if i <= to_integer(y_t) then y_le(i) <= '1'; end if;
            end loop;
            y_m1 <= y_m;
            y_l1 <= y_l;
            s_lnq <= r_ln(to_integer(y_a));
            -- marked, or empty
            for i in 0 to 15 loop
                if i mod 4 = 3 then
                    y_d(i) <= s_lnq(i) or (y_ge(i) and y_le(i) and y_m1);
                else
                    y_d(i) <= s_lnq(i) or (y_ge(i) and y_le(i) and y_l1);
                end if;
            end loop;
            if y_c1 = '1' then y_d <= (others => '0'); end if;
            y_wa <= y_a1;
            y_we <= y_r1 or y_c1;
            if y_we = '1' then
                r_ln(to_integer(y_wa)) <= y_d;
            end if;
            if y_c1 = '1' then y_q <= s_lnq; end if;
        end if;
    end process;

    -- the lashes at F7 (s_cov: 0 .. 3 for a pixel), and the shade of their mirror image, softened to about 8 pixels
    s_l4 <= y_q(3 downto 0)   when s_x(1 downto 0) = 2 else
            y_q(7 downto 4)   when s_x(1 downto 0) = 3 else
            y_q(11 downto 8)  when s_x(1 downto 0) = 0 else
            y_q(15 downto 12);
    s_cov(1) <= (s_l4(0) and s_l4(1)) or (s_l4(0) and s_l4(2)) or (s_l4(1) and s_l4(2));
    s_cov(0) <= s_l4(0) xor s_l4(1) xor s_l4(2);

    p_lin : process(clk)
    begin
        if rising_edge(clk) then
            if s_x(1 downto 0) = 2 then
                b_c  <= "00" & s_l4(3);
                b_st <= signed("00" & b_c & "00") - signed("0" & b_a(8 downto 3));
            elsif s_l4(3) = '1' then
                b_c  <= b_c + 1;
            end if;
            b_a <= unsigned(signed(b_a) + resize(b_st, 9));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The room, as the wet eye mirrors it: the cells read along qx and qy, both shrunk toward the iris's edge (p_mul, clock 1), so the picture
    -- bulges. Four neighbours for every two pixels: even and odd rows lie in RAMs of their own, the two columns come one after the other.
    -- The picture is 32 rows low in its count (row 5 upside down). s_rst: how strongly it shows, less toward the picture's edges, nothing
    -- beyond the iris.
    ---------------------------------------------------------------------------
    p_room : process(clk)
        variable v_r : unsigned(5 downto 0);
        variable v_y, v_a, v_o : unsigned(5 downto 0);
        variable v_d : signed(12 downto 0);
        variable v_g : std_logic;
        variable v_i : unsigned(9 downto 0);
        variable v_j : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            -- straight lines over 32 pixels, a step every other one; sixteenths of a cell
            if s_ep = 5 then
                if s_x(4) = '0' then
                    f_xs <= s_m(11 downto 0) + signed('0' & s_so) - signed(f_x(15 downto 4));
                else
                    f_ys <= s_m(10 downto 0) + signed(s_sq) - signed(f_y(14 downto 4));
                end if;
            end if;
            if s_x(0) = '1' then
                f_x <= f_x + unsigned(resize(f_xs, 16));
                f_y <= f_y + unsigned(resize(f_ys, 15));
            end if;
            -- addresses; a cell being renewed is read first
            v_r := (not f_y(13)) & f_y(12 downto 8);
            f_c <= f_x(14 downto 8) + resize(s_x(0 downto 0), 7);
            f_e <= resize(shift_right(v_r + 1, 1), 5);
            f_o <= v_r(5 downto 1);
            f_h <= '0';
            if z(4) = '1' then
                f_c <= h_w2 xor (6 downto 0 => not s_sw(1));
                f_e <= k_fy(21 downto 17);
                f_o <= k_fy(21 downto 17);
                f_h <= '1';
            end if;
            if r_we = '1' and r_wo = '0' then
                r_rme(to_integer(unsigned(r_wa))) <= std_logic_vector(z_co);
            end if;
            if r_we = '1' and r_wo = '1' then
                r_rmo(to_integer(unsigned(r_wa))) <= std_logic_vector(z_co);
            end if;
            s_rmeq <= r_rme(to_integer(f_e & f_c));
            s_rmoq <= r_rmo(to_integer(f_o & f_c));
            f_h1   <= f_h;
            f_h2   <= f_h1;
            f_h3   <= f_h2;
            f_h4   <= f_h3;
            f_me   <= unsigned(s_rmeq);
            f_mo   <= unsigned(s_rmoq);
            -- between two columns
            if s_x(0) = '1' then
                f_f0 <= not f_x(7 downto 4);
                f_f1 <= not f_f0;
                f_ep <= f_umul(f_me, f_f0);
                f_op <= f_umul(f_mo, f_f0);
                if f_h3 = '0' and f_h4 = '0' then
                    f_e2 <= f_e1 + f_ep;
                    f_o2 <= f_o1 + f_op;
                end if;
            else
                f_ep <= f_umul(f_me, f_f1);
                f_op <= f_umul(f_mo, f_f1);
                f_e1 <= f_ep;
                f_o1 <= f_op;
            end if;
            -- between two rows
            f_d  <= f_s(f_o2) - f_s(f_e2);
            f_e3 <= f_e2;
            v_d  := signed('0' & f_e3 & "1000") + f_mul(f_d, f_y(7 downto 4) xor (3 downto 0 => v_r(0)));
            s_rm <= unsigned(v_d(11 downto 4));

            -- strength
            v_y := (f_y(12 downto 7) xor (5 downto 0 => not f_y(14))) or (5 downto 0 => f_y(13) xnor f_y(14));
            v_o := f_x(13 downto 8) xor (5 downto 0 => not f_x(14));       -- how far into the last 16 cells to the left or right (SD's picture has 96)
            if f_x(15) = '1' or (s_sd and v_o(5) and v_o(4)) = '1' then
                v_a := "111111";
            elsif v_o(5) = '1' and v_o(4) /= s_sd then
                v_a := '0' & v_o(3 downto 0) & '0';
            else
                v_a := "000000";
            end if;
            f_s0 <= ('0' & v_y) + v_a;
            f_sm <= ("00" & n_r(14 downto 9)) + f_s0;
            if x_wh(5) = '1' or f_sm(7) = '1' or (f_sm(6) and f_sm(5)) = '1' then
                f_fd <= "00000";
            elsif f_sm(6) = '0' and f_sm(5) = '0' then
                f_fd <= "11111";
            else
                f_fd <= not (f_sm(6) & f_sm(4 downto 1));
            end if;
            f_g   <= f_umul(f_fd, s_k5);
            s_rst <= f_g(10 downto 5);

            -- its colour: the nearest of the 4 x 4 cells, by a grain that stands still instead of a blend
            v_g  := s_x(1) xor s_ln(0);                                    -- -2 .. 1 quarters of such a cell
            v_i  := f_y(13 downto 4) + unsigned'((9 downto 5 => not v_g) & (s_x(2) xor s_ln(1)) & "0000");
            v_g  := s_x(1) xor s_ln(1);
            v_j  := f_x(14 downto 4) + unsigned'((10 downto 5 => not v_g) & (s_x(2) xor s_ln(0)) & "0000");
            f_ca <= v_i(9 downto 6) & v_j(10 downto 6);
            if z_cwe = '1' then
                r_rc(to_integer(unsigned(z_cwa))) <= z_cwd;
            end if;
            s_rcq <= r_rc(to_integer(f_ca xor "100000000"));
            if s_x(0) = '1' then s_rcc <= s_rcq(7 downto 4); else s_rcc <= s_rcq(3 downto 0); end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The window in the cornea: four panes, 76 x 102 u, a little askew. The processor says where it lies on the line, in half u, and how much
    -- of the line it covers. s_wn = 0 .. 4 at F14.
    ---------------------------------------------------------------------------
    p_win : process(clk)
        variable v_t : unsigned(11 downto 0);
        variable v_c : unsigned(2 downto 0);
    begin
        if rising_edge(clk) then
            if w_wx = '1' then
                w_px  <= c_a(11 downto 0);
            elsif p_av(64) = '1' or s_c0 = '1' then
                w_px  <= w_px + f_s(s_vstep);
            end if;
            if w_wr = '1' then
                w_row <= unsigned(c_a(5 downto 3));
            end if;
            -- from the middle of a pane: 32 half u of it, then an edge of four
            w_ax <= (w_px xor (11 downto 0 => w_px(11))) - 42;
            v_t  := unsigned(w_ax xor (11 downto 0 => w_ax(11)));
            v_c  := "000";
            if v_t(11 downto 5) = 0 then
                v_c := "100";
            elsif v_t(11 downto 2) = 8 then
                v_c := "100" - ('0' & v_t(1 downto 0));
            end if;
            if v_c < w_row then s_wn <= v_c; else s_wn <= w_row; end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Light to picture. F8 .. F10 add up LU: fibres or white with its veins, light over the radius, shade of the lids and of the mirrored
    -- lashes, the pupil's edge; F11 the place in the tables (four materials: iris, half, ruff, white, 64 steps of 8 LU, a fixed grain between
    -- the steps); F13 the picture's light and colour
    ---------------------------------------------------------------------------
    p_mix : process(clk)
        variable v_m : unsigned(9 downto 0);
        variable v_c : unsigned(4 downto 0);
        variable v_p : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            -- F8
            x_wh <= x_wh(8 downto 5) & n_r(15);
            if x_wh(7) = '1' then
                v_m := to_unsigned(313, 10) - (e_c & "000");
            else
                v_m := "00" & i_tx;
            end if;
            x_1 <= resize(f_s(v_m), 13) + resize(l_v1, 13);
            x_2 <= ('0' & d_s(12 downto 4)) + ("00" & (s_cov and (1 downto 0 => s_hang)) & b_a(7 downto 2));
            if x_wh(7) = '1' then x_4 <= (others => '0'); else x_4 <= resize(n_g(12 downto 4), 10); end if;
            x_in(8) <= not d_i(18) and x_dn;
            x_in(13 downto 9) <= x_in(12 downto 8);
            -- F9; the pupil's edge: dark for 27 u, darker still for the last three; how far to the ruff, which the fibres make ragged
            x_3  <= x_1 - f_s(x_2) + x_4;
            x_bk <= n_p(16);
            if n_p(15 downto 11) /= "00000" then
                x_pb <= "00000";
            elsif n_p(10 downto 8) /= "000" then
                x_pb <= "00" & unsigned(not n_p(10 downto 8));
            else
                x_pb <= 22 - resize(unsigned(n_p(7 downto 4)), 5);
            end if;
            x_pc <= n_p(14 downto 4) - f_s(i_tx(7 downto 1));
            if n_p(15 downto 14) /= "00" then x_pc <= "01111111111"; end if;
            -- F10. The ruff's colour turns into the iris's over 20 u, as a grain
            v_c := "000" & (s_x(1) xor s_ln(0)) & (s_x(2) xor s_ln(1));
            if x_in(9) = '0' or (x_bk = '1' and x_wh(9) = '0') then
                x_5 <= (others => '0');
            else
                v_p := (others => '0');
                if x_wh(9) = '0' then
                    v_p(7 downto 3) := signed(x_pb);
                    if x_pc(10) = '0' and x_pc(9 downto 8) /= "00" then
                        v_p(6) := '1';
                    elsif x_pc(10) = '0' and x_pc(7) = '1' then
                        v_p(5 downto 3) := x_pc(6 downto 4);
                    end if;
                end if;
                v_p(2 downto 0) := s_x(0) & (s_x(1) xor s_ln(0)) & (s_x(2) xor s_ln(1));       -- (the output's [1 2 1] turns this grain into steps between the steps)
                x_5 <= x_3 - v_p;
            end if;
            if x_wh(9) = '1' and s_sw(3) = '0' then
                x_z10 <= "11";
            elsif x_wh(9) = '1' or x_pc(10 downto 5) >= resize(signed('0' & v_c(1 downto 0)), 6) + 5 then
                x_z10 <= "00";
            else
                x_z10 <= "10";
            end if;
            -- F11
            x_ix(7 downto 6) <= x_z10;
            if x_5(12) = '1' then
                x_ix(5 downto 0) <= "000000";
            elsif x_5(11 downto 9) /= "000" then
                x_ix(5 downto 0) <= "111111";
            else
                x_ix(5 downto 0) <= unsigned(x_5(8 downto 3));
            end if;
            -- F12, F13
            if w_ty = '1' then
                r_ty(to_integer(s_ta(7 downto 0))) <= std_logic_vector(c_a(15 downto 0));
            end if;
            s_tyq <= r_ty(to_integer(x_ix));
            x_ya  <= unsigned(s_tyq(9 downto 0));
            x_sa  <= unsigned(s_tyq(15 downto 10));
            x_z12 <= x_ix(7 downto 6);
            -- colour: the material's, times what the light leaves of it; it comes two pixels late
            if w_col = '1' then
                s_col <= s_col(23 downto 0) & std_logic_vector(c_a(7 downto 0));
            end if;
            if x_z12 = 3 then                                               -- the white: a little red, by its light like all colour
                if s_x(0) = '1' then
                    x_cs <= signed("1111" & not x_tp(5 downto 2));          -- (a quarter of it, less than nothing; a grain between the steps)
                    if x_tp(1 downto 0) <= ((s_x(2) xor s_ln(0)) & (s_x(1) xor s_ln(1))) then x_cs <= signed("1111" & not x_tp(5 downto 2)) + 1; end if;
                else
                    x_cs <= signed("00" & x_tp);
                end if;
            elsif x_z12 = 0 then
                if s_x(0) = '1' then x_cs <= signed(s_col(31 downto 24)); else x_cs <= signed(s_col(23 downto 16)); end if;
            else
                if s_x(0) = '1' then x_cs <= signed(s_col(15 downto 8)); else x_cs <= signed(s_col(7 downto 0)); end if;
            end if;
            x_ql <= f_mul(x_cs, x_sa(2 downto 0));
            x_qh <= f_mul(x_cs, x_sa(5 downto 3));
            x_ca <= resize(shift_right(resize(x_ql, 14) + (x_qh & "000"), 6), 8);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- What lies around the eye: a list of skin over the distance from the lids (or the scene, darker toward them), under the lashes; inside
    -- the eye this lane carries the room. Then the sum, with the window and the wet line along the lower lid.
    ---------------------------------------------------------------------------
    p_skin : process(clk)
        variable v_l : signed(13 downto 0);
        variable v_u : unsigned(14 downto 0);
        variable v_i : unsigned(9 downto 0);
        variable v_g : unsigned(5 downto 0);
        variable v_e : signed(7 downto 0);
        variable v_b : signed(5 downto 0);
        variable v_r : unsigned(5 downto 0);
    begin
        if rising_edge(clk) then
            -- F6, F7: below the lower lid; the place in the list there (2 u a step, then 8)
            v_l := not d_l(17 downto 4);
            x_lo <= x_lo(8 downto 6) & d_l(17);
            if v_l(12 downto 9) = "0000" then
                x_l6 <= ("101" & unsigned(v_l(8 downto 4)));
                x_g6 <= unsigned(v_l(3 downto 2));
            else
                x_l6 <= to_unsigned(184, 8) + resize(unsigned(v_l(12 downto 6)), 8);
                x_g6 <= unsigned(v_l(5 downto 4));
            end if;
            x_g7 <= x_g6;
            x_l7 <= x_l6;
            x_e6 <= "11";
            if v_l(13 downto 4) = 0 or v_l(13 downto 4) = -1 then x_e6 <= unsigned(v_l(3 downto 2)) xor (1 downto 0 => v_l(13)); end if;
            x_e7 <= x_e6;
            x_dn <= not x_lo(6);
            -- the wet line: strongest at the lid, gone 8 u above it (x_tl), brighter here and there (x_ta)
            if d_run = '0' then
                x_ta <= (others => '0');
            else
                case to_integer(d_kk(6 downto 1)) is
                    when 9 | 12 | 13 | 15 | 19 | 23 | 25 | 29 | 30 | 32 | 34 | 37 | 38 =>
                        if x_ta(7 downto 6) /= "11" then x_ta <= x_ta + (s_vstep & '0'); end if;
                    when others =>
                        if x_ta(7 downto 3) /= "00000" then x_ta <= x_ta - (s_vstep & '0'); end if;
                end case;
            end if;
            x_tl6 <= (others => '0');
            if d_l(17 downto 10) = 0 then x_tl6 <= unsigned(not d_l(9 downto 4)); end if;
            x_tl <= x_tl6; x_tl8 <= x_tl; x_tl9 <= x_tl8;
            -- F8
            v_u := unsigned(not d_i(18 downto 4));
            if x_lo(7) = '1' then
                v_i := x_l7 & x_g7;
            elsif v_u(12 downto 5) > 159 then
                v_i := to_unsigned(159 * 4, 10);
            else
                v_i := v_u(12 downto 3);
            end if;
            v_i  := v_i + unsigned'(s_x(0) & (s_x(1) xor s_ln(0)));       -- (a fixed grain between the steps)
            x_pa <= v_i(9 downto 2);
            x_e8 <= x_e7; x_e9 <= x_e8;
            x_cv8 <= s_cov; x_cv9 <= x_cv8;
            -- F9
            s_prq <= r_pr(to_integer(x_pa));
            x_nr  <= '0';
            if x_lo(8) = '1' then
                if x_pa < 181 then x_nr <= '1'; end if;
            elsif x_pa < 5 then
                x_nr <= '1';
            end if;
            if x_lo(8) = '1' and x_pa(6) = '0' then
                x_sg <= ('0' & x_pa(4 downto 0)) + 14;
            elsif x_lo(8) = '0' and x_pa < 44 then
                x_sg <= x_pa(5 downto 0) + 14;
            else
                x_sg <= to_unsigned(58, 6);
            end if;
            -- F10
            if x_in(9) = '1' then
                x_by <= s_rm;
                x_bc <= signed(resize(signed(s_rcc), 5) & '0');
                x_bg <= s_rst;
                if x_tl9 /= 0 then
                    x_by <= x_tl9 & "00";
                    x_bc <= (others => '0');
                    x_bg <= ('0' & x_ta(7 downto 3)) + 14;
                end if;
            else
                if s_sw(1) = '1' and x_nr = '0' then
                    x_by <= unsigned(s_lvq(15 downto 8));
                    x_bc <= signed(s_lvq(7 downto 2));
                    if x_sg > s_k6 then v_g := s_k6; else v_g := x_sg; end if;
                else
                    x_by <= unsigned(s_prq(15 downto 8));
                    if s_x(0) = '0' then v_b := resize(signed(s_prq(7 downto 4)), 6); else v_b := resize(signed(s_prq(3 downto 0)), 6); end if;
                    x_bc <= v_b;
                    v_g := (others => '1');
                    if x_lo(9) = '1' and x_e9 /= 3 then v_g := '1' & x_e9 & "000"; end if;
                end if;
                case x_cv9 is
                    when "00"   => x_bg <= v_g;
                    when "01"   => x_bg <= shift_right(v_g, 1);
                    when "10"   => x_bg <= shift_right(v_g, 2);
                    when others => x_bg <= (others => '0');
                end case;
            end if;
            -- F11, F12, F13
            x_bl <= f_umul(x_by, x_bg(2 downto 0));
            x_bh <= f_umul(x_by, x_bg(5 downto 3));
            x_yb <= resize(shift_right(resize(x_bl, 14) + (x_bh & "000"), 4), 10);
            x_kl <= f_mul(x_bc, x_bg(2 downto 0));
            x_kh <= f_mul(x_bc, x_bg(5 downto 3));
            x_cb <= resize(shift_right(resize(x_kl, 12) + (x_kh & "000"), 4), 8);
            x_yb1 <= x_yb;
            x_cb1 <= x_cb;
            -- F14
            x_yc <= ('0' & x_ya) + ('0' & x_yb1);
            x_cc <= resize(x_ca, 9) + resize(x_cb1, 9);
            -- red in the white: toward the corners, and where a vein runs
            x_c8 <= e_c(2 downto 1); x_c9 <= x_c8;
            if d_kk(6) = '1' or (d_kk(5) and d_kk(3)) = '1' then v_e := signed('0' & d_kk) - 59; else v_e := signed('0' & not d_kk) - 106; end if;
            if v_e(7) = '1' then x_rd <= (others => '0'); else x_rd <= unsigned(v_e(4 downto 0)); end if;
            v_r  := ('0' & x_rd) + unsigned'(0 => s_x(1) xor s_ln(0));    -- (a grain between the steps)
            x_tp <= ('0' & v_r(5 downto 1)) + ((x_c9 or x_c8) & "000");     -- (each kind is in every other pixel only)
            -- F15: the window, 160 a quarter
            x_sp <= (others => '0');
            if x_in(13) = '1' then
                x_sp <= ('0' & s_wn(1 downto 0) & s_wn(1 downto 0) & "00000") or (9 downto 0 => s_wn(2));
            end if;
            x_yd <= x_yc + ('0' & x_sp);
            if x_sp(9) = '1' then
                x_cd <= (others => '0');
            else
                x_cd <= x_cc;
            end if;
            -- F16
            s_ec <= x_cd;
            if x_yd(10) = '1' or x_yd(9 downto 7) = "111" then
                s_ey <= to_unsigned(703, 10);
            elsif x_yd(9) = '1' then
                s_ey <= "10" & x_yd(8 downto 1);                           -- the room's light on top of a bright place counts half
            else
                s_ey <= x_yd(9 downto 0);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The processor. Four clocks an instruction: address of the instruction, instruction, address of the number, number; it is used in the
    -- first clock of the next one, which waits while a multiplication (32) or a shift (2 a place) runs. It never stops; a new field sets a
    -- flag, and starts it over only if the last one's was never seen. Interrupt: a line has left the pipe. It goes to address 1; "st >rti"
    -- goes back. The tables are written only between two lines: the processor waits for that.
    ---------------------------------------------------------------------------
    p_rpm : process(clk)
    begin
        if rising_edge(clk) then
            if c_we = '1' then
                r_pm(to_integer(c_ad)) <= std_logic_vector(c_a(15 downto 0));
            end if;
            s_pmq <= r_pm(to_integer(c_ra));
            s_phq <= r_ph(to_integer(c_pc(7 downto 0)));
        end if;
    end process;

    c_ad(C_PMA - 1) <= '0';
    c_ad(C_PMA - 2 downto 2) <= unsigned(c_ir(C_PMA - 2 downto 2));
    c_ad(1) <= c_ir(1) or (c_ir(11) and c_xr(1));
    c_ad(0) <= c_ir(0) or (c_ir(10) and c_xr(0));
    c_ra    <= c_ad when c_ph(1) = '1' else c_pc(C_PMA - 1 downto 0);

    p_cpu : process(clk)
        variable v_m : std_logic_vector(15 downto 0);
        variable v_s : signed(17 downto 0);
    begin
        if rising_edge(clk) then
            -- numbers from outside (.in)
            case to_integer(c_ad(3 downto 0)) is
                when 0      => c_in <= '0' & registers_in(0) & "00000";
                when 1      => c_in <= '0' & s_lbl2 & "00000";
                when 2      => c_in <= '0' & registers_in(2) & "00000";
                when 3      => c_in <= '0' & registers_in(3) & "00000";
                when 4      => c_in <= '0' & registers_in(4) & "00000";
                when 5      => c_in <= '0' & registers_in(5) & "00000";
                when 6      => c_in <= s_ff & "000" & x"000";
                when 7      => c_in <= '0' & registers_in(7) & "00000";
                when 8      => c_in <= std_logic_vector(resize(signed(u_q2(15 downto 6)), 16));
                when 9      => c_in <= "0000000000" & std_logic_vector(k_fy(21 downto 16));
                when 10     => c_in <= s_il & x"000" & s_slow & s_vc;
                when 11     => c_in <= "0000000000" & u_q2(5 downto 0);
                when 12     => c_in <= s_sw(0) & "000" & x"000";
                when 13     => c_in <= s_sw(1) & "000" & x"000";
                when 14     => c_in <= s_sw(2) & "000" & x"000";
                when others => c_in <= s_sw(3) & "000" & x"000";
            end case;
            if c_ad(4) = '1' then
                c_in <= std_logic_vector(c_a(15 downto 0));
            end if;

            c_we <= '0';
            c_ow <= '0';
            c_ex <= '0';
            if s_fld = '1' and (s_ff = '1' or c_on = '0') then
                c_on  <= '1';
                c_ph  <= "00";
                c_pc  <= (others => '0');
                c_cnt <= (others => '0');
                c_mu  <= '0';
                c_is  <= '0';
            elsif c_on = '1' then
                case to_integer(c_ph) is
                    when 0 =>
                        if c_cnt /= 0 then
                            c_cnt <= c_cnt - 1;
                        elsif c_is = '0' and s_tk = '1' then                      -- an interrupt; one more clock here for its address
                            c_is <= '1';
                            c_sp <= c_pc;
                            c_sx <= c_xr;
                            c_pc <= to_unsigned(1, C_PMA + 1);
                        else
                            c_ph <= "01";
                        end if;
                    when 1 =>
                        c_ph <= "10";
                        if c_pc(C_PMA) = '1' then c_ir <= s_phq; else c_ir <= s_pmq; end if;
                        c_pc <= c_pc + 1;
                    when 2 =>
                        if not (c_ir(15 downto 14) = "10" and c_ir(9) = '1' and c_ir(6) = '1' and b_on = '1') then
                            c_ph <= "11";
                            c_we <= c_ir(15) and not c_ir(14) and not c_ir(9);
                            c_ow <= c_ir(15) and not c_ir(14) and c_ir(9);
                        end if;
                    when others =>
                        c_ph <= "00";
                        c_ex <= not c_ir(15) and not c_ir(14);
                        c_mu <= not c_ir(15) and c_ir(14) and not c_ir(13) and not c_ir(12);
                        if c_ir(15 downto 13) = "010" then                        -- mul, shr
                            if c_ir(12) = '0' then
                                c_cnt <= "100000";
                            else
                                c_cnt <= unsigned(c_ir(5 downto 0));
                            end if;
                        end if;
                        if c_ir(15 downto 14) = "11" and (c_ir(13 downto 12) = "00" or (c_ir(12) and c_a(16)) = '1' or (c_ir(13) and not c_a(16)) = '1') then
                            c_pc <= unsigned(c_ir(C_PMA downto 0));           -- jmp, jn, jp
                        end if;
                        if w_rti = '1' then
                            c_pc <= c_sp;
                            c_is <= '0';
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
            if c_ph = 3 and ((c_ir(15 downto 12) = "0100") or (c_ir(15 downto 13) = "011" and c_a(16) /= c_ir(12))) then
                c_a <= (others => '0');                                           -- mul begins; cn, cp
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

            -- x, and what an interrupt left of it
            if w_x = '1' then
                c_xr <= std_logic_vector(c_a(1 downto 0));
            elsif w_rti = '1' then
                c_xr <= c_sx;
            end if;

            -- the flags
            if s_fld = '1' then
                s_ff <= '1';
            elsif w_fd = '1' then
                s_ff <= '0';
            end if;
            if s_fld = '1' or w_rti = '1' then
                s_tk <= '0';
            elsif s_go = '1' or w_tk = '1' then
                s_tk <= '1';
            end if;
        end if;
    end process;

    -- what it hands out (.out)
    w_x   <= c_ow and c_ir(8) and c_ir(4) and not c_ir(10);
    w_yk  <= c_ow and c_ir(8) and c_ir(3) and not c_ir(10);
    w_qx  <= c_ow and c_ir(8) and c_ir(2) and not c_ir(10);
    w_qy  <= c_ow and c_ir(8) and c_ir(1) and not c_ir(10);
    w_wx  <= c_ow and c_ir(8) and c_ir(0) and not c_ir(10);
    w_rti <= c_ow and c_ir(7) and c_ir(3) and not c_ir(10);
    w_fd  <= c_ow and c_ir(7) and c_ir(2) and not c_ir(10);
    w_tk  <= c_ow and c_ir(7) and c_ir(1) and not c_ir(10);
    w_wr  <= c_ow and c_ir(7) and c_ir(0) and not c_ir(10);
    w_out <= c_ow and c_ir(6) and c_ir(4) and not c_ir(10);
    w_ty  <= c_ow and c_ir(6) and c_ir(3) and not c_ir(10);
    w_col <= c_ow and c_ir(7) and c_ir(4) and not c_ir(10);
    w_ta  <= c_ow and c_ir(5) and c_ir(4) and not c_ir(10);
    w_sa  <= c_ow and c_ir(5) and c_ir(3) and not c_ir(10);
    w_fc  <= c_ow and c_ir(5) and c_ir(2) and not c_ir(10);
    w_yp  <= c_ow and c_ir(5) and c_ir(1) and not c_ir(10);

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if w_ta = '1' then s_ta <= unsigned(c_a(7 downto 0)); end if;
            if w_sa = '1' then s_sa <= unsigned(c_a(7 downto 0)); end if;
            if w_fc = '1' then s_fc <= unsigned(c_a(12 downto 0)); end if;
            if c_ow = '1' and c_ir(10) = '1' then
                if c_ir(8) = '1' and c_ir(4) = '1' then s_qsx <= unsigned(c_a(14 downto 0)); end if;
                if c_ir(8) = '1' and c_ir(2) = '1' then s_hu  <= c_a(11 downto 0); end if;
                if c_ir(8) = '1' and c_ir(1) = '1' then s_hl  <= unsigned(c_a(10 downto 0)); end if;
                if c_ir(8) = '1' and c_ir(0) = '1' then s_hup <= c_a(10 downto 0); end if;
                if c_ir(7) = '1' and c_ir(4) = '1' then s_hlp <= unsigned(c_a(9 downto 0)); end if;
                if c_ir(7) = '1' and c_ir(3) = '1' then s_ilu <= unsigned(c_a(8 downto 0)); s_hang <= c_a(16); end if;
                if c_ir(7) = '1' and c_ir(2) = '1' then s_vw  <= unsigned(c_a(4 downto 0)); end if;
                if c_ir(7) = '1' and c_ir(1) = '1' then s_k5  <= unsigned(c_a(5 downto 0)); end if;
                if c_ir(7) = '1' and c_ir(0) = '1' then s_k6  <= unsigned(c_a(5 downto 0)); end if;
                if c_ir(5) = '1' and c_ir(4) = '1' then s_so  <= std_logic_vector(c_a(10 downto 0)); end if;
                if c_ir(5) = '1' and c_ir(3) = '1' then s_sq  <= std_logic_vector(c_a(10 downto 0)); end if;
            end if;
            -- the painter's constants by timing: last and first knot, half pixels a line (in sixteenths), 1 / length of the lower lashes, how
            -- far below the lid's edge they show
            if s_sd = '1' then
                s_kr <= to_unsigned(69, 7); s_sl <= to_unsigned(10, 7); s_ill <= to_unsigned(225, 9); s_yl0 <= to_unsigned(33, 7);
            else
                s_kr <= to_unsigned(79, 7); s_sl <= to_unsigned(0, 7);  s_ill <= to_unsigned(168, 9); s_yl0 <= to_unsigned(44, 7);
                if s_720 = '0' then s_ill <= to_unsigned(225, 9); s_yl0 <= to_unsigned(66, 7); end if;
            end if;
            case to_integer(unsigned'(s_sd & (s_vc(0) and s_sd) & s_il)) is
                when 7      => s_ydy <= to_unsigned(72, 7);
                when 6      => s_ydy <= to_unsigned(36, 7);
                when 5      => s_ydy <= to_unsigned(60, 7);
                when 4      => s_ydy <= to_unsigned(30, 7);
                when 0 | 2  => s_ydy <= to_unsigned(32, 7);
                when others => s_ydy <= to_unsigned(64, 7);
            end case;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Output: black / neutral outside the line, [1 2 1] / 4, gate. Colour comes on one set of wires,
    -- Cb with even pixels and Cr with odd ones, and is smoothed among its own.
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_s  : unsigned(11 downto 0);
        variable v_c  : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            -- C_E + 1
            if p_av(C_E) = '1' then                                           -- (outside the line the last pixel stays)
                s_oy0 <= s_ey;
            end if;
            -- C_E + 3
            s_oy1 <= s_oy0;
            v_s   := resize(s_oy0, 12) + resize(s_oy1 & '0', 12) + resize(s_oy2, 12) + 2;
            s_oyf <= v_s(11 downto 2);
            if p_av(C_E + 2) = '0' then                                       -- the first pixel is its own neighbour on the left, as the last is on the right
                s_oy2 <= s_oy0;
            else
                s_oy2 <= s_oy1;
            end if;
            -- colour: C_E, then two pixels before, and four
            s_oc0 <= s_ec;
            s_oc1 <= s_oc0;
            s_oc2 <= s_oc1;
            s_oc3 <= s_oc2;
            v_c   := resize(s_ec, 12) + resize(s_oc1 & '0', 12) + resize(s_oc3, 12);
            if v_c(11 downto 9) = "000" or v_c(11 downto 9) = "111" then
                s_ocf <= v_c(9 downto 0);
            else
                s_ocf <= v_c(11) & (8 downto 0 => not v_c(11));
            end if;
            s_oc4 <= s_ocf;

            -- C_E + 4 (inside the program U is Cb and V is Cr; the hardware has them the other way round)
            if p_av(C_LAT - 1) = '1' then
                s_out.y <= std_logic_vector(s_oyf + 64);
                if s_x(0) = '0' then                                          -- s_ocf is an even pixel's: Cb
                    s_out.v <= (not s_ocf(9)) & std_logic_vector(s_ocf(8 downto 0));
                    s_out.u <= (not s_oc4(9)) & std_logic_vector(s_oc4(8 downto 0));
                else
                    s_out.u <= (not s_ocf(9)) & std_logic_vector(s_ocf(8 downto 0));
                    s_out.v <= (not s_oc4(9)) & std_logic_vector(s_oc4(8 downto 0));
                end if;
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
