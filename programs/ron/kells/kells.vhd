-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- KELLS: a page of knotwork without an end. Ribbons run over and under each other, inside every ribbon runs a second knot, and inside
-- the strands of that one a third. The slider goes from the whole page into a single ribbon.
--
--   p_tid     timing class from the timing ID;  p_gavid  generated avid;  p_in  input, source, field start;  p_osc  the built-in picture
--   p_smo     the camera's light becomes the ribbons' width (a table the processor writes), then smooth: m_s, 4096 = half a tile
--   p_view    xa, ya = the place on the page (7 bits of tile, 21 below), one adder an axis: the step along the line, and between the
--             lines the words of a list from the processor's memory
--   p_cloth   the sway of S8
--   p_tile    the tile's place in its mirrored panel, the rule: two strands cross, or two arcs part
--   p_cor     distance and angle round the corner of an arc, in 11 steps; a crossing goes through untouched
--   p_rib     place across the ribbon, divided by its width; rim, seam between two arcs, shadow under the upper ribbon
--   p_col     the colour that runs along the ribbon
--   p_k2      the second knot in the ribbon's own plane (straight corners);  p_k3  the third in the strand's
--   p_mix     which layer is seen: shade as a sum of logs, colour from the palette as logs, two tables back to light and colour
--   p_cpu     a tiny processor for everything that happens once a field; its program is in this file, in the lines that start with "--|"
--   p_out     luma x 11/16 of the range, [1 2 1] on Y, U and V, blanking gate, U / V swapped for the hardware
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture kells of program_top is

    constant C_E   : natural := 52;            -- the picture's last stage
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

    -- the same for two unsigned numbers
    function f_mulu(a : unsigned; g : unsigned) return unsigned is
        constant n : natural := a'length;
        constant m : natural := g'length;
        variable aa  : unsigned(n downto 0);
        variable gg  : unsigned(m - 1 downto 0);
        variable acc : unsigned(n downto 0);
        variable sh  : unsigned(n downto 0);
        variable p   : unsigned(n + m - 1 downto 0);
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

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r16  is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_r16b is array (0 to 511)  of std_logic_vector(15 downto 0);
    type t_r12  is array (0 to 255)  of std_logic_vector(11 downto 0);
    type t_r8   is array (0 to 511)  of std_logic_vector(7 downto 0);
    type t_r8b  is array (0 to 255)  of std_logic_vector(7 downto 0);
    type t_r4   is array (0 to 1023) of std_logic_vector(3 downto 0);
    signal r_lv  : t_r16 := (others => (others => '0'));                   -- syncs and avid on their way
    signal r_sm  : t_r16 := (others => (others => '0'));                   -- the smooth width, one line, every 8th pixel
    signal r_wd  : t_r12 := (others => x"BA0");                            -- light -> width (written by the processor)
    signal r_xt  : t_r8  := (others => (others => '0'));                   -- layer, place across -> shade (written by the processor)
    signal r_py  : t_r8b := (others => (others => '1'));                   -- the palette: light (written by the processor)
    signal r_pc  : t_r8  := (others => x"7F");                             -- U and V, sign and size (written by the processor)
    signal r_da, r_db, r_d1, r_d2, r_de, r_dm : t_r16 := (others => (others => '0'));   -- short delays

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

    function f_x8(s : string) return t_r8 is
        variable r : t_r8;
    begin
        for i in 0 to 511 loop
            r(i) := f_hex(s(s'low + 2 * i)) & f_hex(s(s'low + 2 * i + 1));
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

    function f_x16b(s : string) return t_r16b is
        variable r : t_r16b;
    begin
        for i in 0 to 511 loop
            r(i) := f_hex(s(s'low + 4 * i)) & f_hex(s(s'low + 4 * i + 1)) & f_hex(s(s'low + 4 * i + 2)) & f_hex(s(s'low + 4 * i + 3));
        end loop;
        return r;
    end function;

    -- C_SN: the cloth's wave, value and slope; C_FO: tile number -> place in the mirrored panel, mirrored; C_RU: the rule of the twelve designs;
    -- C_KC: one over the width, and how much less at the next step; C_RC: one over the distance from a corner; C_XP: log -> light
    constant C_SN : t_r16 := f_x16(
        "000F020F040F060F080F0A0F0C0F0E0F100F120F13EF15EF17CF19CF1BAF1D8F1F6F214E230F24EE26AE286E2A2E2BED2D8D" &
        "2F2D30CD326D340C358C370C388B39EC3B6B3CCA3E0B3F6A40A941CA43094429454846484748484749274A074AE64BA64C66" &
        "4D254DC54E654F044F834FE4506350C251025142518251C151E051E051E051E051FF51DE519E515E511E50DD507C4FFD4F9C" &
        "4F1B4E7B4DDB4D3A4C7A4BBA4AF94A19493948584758465845574437431641D740B63F753E163CD53B7439F5389437143594" &
        "3413327330D32F332D932BF22A32287226B224F1231221511F711D911BB119D117D115F113F1121110110E110C110A110811" &
        "0611041102110011FE11FC11FA11F811F611F411F211F011EE11EC31EA31E851E651E471E291E0B1DED2DD11DB32D972D7B2" &
        "D5F2D433D293D0F3CF53CDB3CC14CA94C914C795C634C4B5C356C215C0B6BF77BE56BD17BBF7BAD8B9D8B8D8B7D9B6F9B619" &
        "B53AB47AB3BAB2FBB25BB1BBB11CB09DB03CAFBDAF5EAF1EAEDEAE9EAE5FAE20AE20AE20AE20AE21AE42AE82AEC2AF02AF43" &
        "AFA4B023B084B105B1A5B245B2E6B3A6B466B527B607B6E7B7C8B8C8B9C8BAC9BBE9BD0ABE49BF6AC0ABC20AC34BC4ACC62B" &
        "C78CC90CCA8CCC0DCDADCF4DD0EDD28DD42ED5EED7AED96EDB2FDD0EDECFE0AFE28FE46FE64FE84FEA2FEC2FEE0FF00FF20F" &
        "F40FF60FF80FFA0FFC0FFE0F");
    constant C_FO : t_r4 := f_x4(
        "0231023102310231023102310231023102310231023102310231023102310231023102310231023102310231023102310231" &
        "0231023102310231023102310231024531024531024531024531024531024531024531024531024531024531024531024531" &
        "0245310245310245310245310245310245310245310245310245310202467531024675310246753102467531024675310246" &
        "7531024675310246753102467531024675310246753102467531024675310246753102467531024675314689753102468975" &
        "3102468975310246897531024689753102468975310246897531024689753102468975310246897531024689753102468975" &
        "3102468975310246753102467531024675310246753102467531024675310246753102467531024675310246753102467531" &
        "0246753102467531024675310246753102467531468975310246897531024689753102468975310246897531024689753102" &
        "4689753102468975310246897531024689753102468975310246897531024689753102468AB9753102468AB9753102468AB9" &
        "753102468AB9753102468AB9753102468AB9753102468AB9753102468AB9753102468AB9753102468AB9753102468AB9B975" &
        "3102468ACDB9753102468ACDB9753102468ACDB9753102468ACDB9753102468ACDB9753102468ACDB9753102468ACDB97531" &
        "02468ACDB9753102468ACDB9");
    constant C_RU : t_r4 := f_x4(
        "086A44A6882E4CE26208AE44AE88624C44A6086A4CE2882EAE446208624CAE887153BD9F157F51BB57F593313F557B91B597" &
        "795BD13B95FF9B395FFDFB11BFD5EA4C2688A2C066844CE2882EC02284E62688EA4C6684A2C0882E4CE284E6C02253359F71" &
        "3F117B5D31DF7D1B51FF9D3B97795B3DFBDDBF91751339D71DBBD17FCC2E086ACC62802626CC6208E2CCA680086ACC2E8026" &
        "CC62620826CCA680E2CC3517715359B395FF1BB957F57399BFD5795B3D1F157FD9335FFD13B13F55F319AE00EA4CE604AAC8" &
        "00A64CE20466C82AEA4CAE00AAC8E6044CE200A6C82A046617F953357355BF91F59331DF9533D17F5B3D1FF13F11F3D539D7" &
        "FD9B51FF15B380E2CC2E00A6C46AEA8026CC2600EAC4CC2E80E2C46A00A626CCEA80EAC42600F9DB35179DF7D933DF7D1BB9" &
        "B7DDF3193D1FF1D359B31D7713B1D7757399375D62C4AE002A48EE0CC46A00A648AA0C6EAE0062C4EE0C2A4800A6C46A0C6E" &
        "48AADBBD17F9B799F3D5B957F593D97715B31FF1D3B573553719FD9BB15F953359F700000000000000000000000000000000" &
        "0000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000" &
        "0000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000" &
        "000000000000000000000000");
    constant C_KC : t_r16 := f_x16(
        "FFE0FFE0FFE0FFE0FFE0FFE0FFE0FFE0FFE0FFE0FFE0FFE0FFE0FFE0FFE0FFE0FFE0FFE0FFE0FFE0FFE0FFE0FFE0FFE0FFE0" &
        "FFE0FFE0FFE0FFE0FFE0FFE0FFE0FFFFF85FF11FEA1FE39FDD7FD7BFD21FCCDFC7DFC31FBE9FBA3FB61FB23FAE5DAABCA73A" &
        "A3FAA0B99D979AB797D6951692548FD48D538AF3889286518431821080107E0F7C2F7A4E788E76CE750D736D71CC704C6ECC" &
        "6D4C6BCB6A6B690A67CB666A652A63E962CA618960695F495E285D295C085B085A0859075828572756475567548753A752C7" &
        "51E6512650674F864EC64E064D464C854BE64B254A8649C54925488547E5474546A54605456444E5444443C5432442A44225" &
        "41844104408440043F843F043E843E033DA43D243CA33C443BC33B643AE33A833A2339C4394338E33883382337C337633703" &
        "36A3364335E33582354334E33483342233E33382334332E232A33242320331A23163310230C2308230432FE22FA22F622F23" &
        "2EC22E822E422E022DC22D822D422D022CC22C822C422C022BC12BA22B622B222AE22AA12A822A422A0229C129A229622921" &
        "290228C2288128622821280227C127A227612742270126E226A126822641262225E125C125A225612541252224E124C124A2" &
        "24612441242223E123C123A1238223412321230122E122C122A2226122412221220121E121C121A2216121412121210120E1" &
        "20C120A12081206120412021");
    constant C_RC : t_r16b := f_x16b(
        "07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF" &
        "07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF" &
        "07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07FF07E007C107A40787076B07500736071C070306EB06D3" &
        "06BC06A60690067B06660652063E062B0618060605F405E205D105C005B005A00590058105720563055505470539052B051E" &
        "0511050504F804EC04E004D404C804BD04B204A7049C04920487047D0473046904600456044D0444043B0432042904210418" &
        "04100408040003F803F003E803E003D903D203CA03C303BC03B503AE03A803A1039B0394038E03870381037B0375036F0369" &
        "0364035E03580353034D03480342033D03380333032E03290324031F031A03150310030C0307030302FE02FA02F502F102EC" &
        "02E802E402E002DC02D802D402D002CC02C802C402C002BC02B902B502B102AE02AA02A702A302A0029C029902950292028F" &
        "028C028802850282027F027C0279027602730270026D026A026702640261025E025C0259025602530251024E024B02490246" &
        "02430241023E023C02390237023402320230022D022B0229022602240222021F021D021B02190216021402120210020E020C" &
        "020A0208020602040202020001FE01FC01FA01F801F601F401F201F001EE01EC01EA01E901E701E501E301E101E001DE01DC" &
        "01DA01D901D701D501D401D201D001CF01CD01CB01CA01C801C701C501C301C201C001BF01BD01BC01BA01B901B701B601B4" &
        "01B301B201B001AF01AD01AC01AA01A901A801A601A501A401A201A101A0019E019D019C019A019901980197019501940193" &
        "01920190018F018E018D018B018A018901880187018601840183018201810180017F017E017D017B017A0179017801770176" &
        "017501740173017201710170016F016E016D016C016B016A0169016801670166016501640163016201610160015F015E015D" &
        "015C015B015A015901580158015701560155015401530152015101500150014F014E014D014C014B014A014A014901480147" &
        "014601460145014401430142014201410140013F013E013E013D013C013B013B013A01390138013801370136013501350134" &
        "013301320132013101300130012F012E012E012D012C012B012B012A01290129012801270127012601250125012401230123" &
        "01220121012101200120011F011E011E011D011C011C011B011B011A01190119011801180117011601160115011501140113" &
        "011301120112011101110110010F010F010E010E010D010D010C010C010B010A010A01090109010801080107010701060106" &
        "010501050104010401030103010201020101010101000100");
    constant C_XP : t_r8 := f_x8(
        "FFFCFAF7F4F2EFECEAE7E5E2E0DEDBD9D6D4D2D0CDCBC9C7C5C3C0BEBCBAB8B6B4B2B0AFADABA9A7A5A4A2A09E9D9B999896" &
        "949391908E8D8B8A888785848281807E7D7B7A79777675747271706F6E6C6B6A6968676664636261605F5E5D5C5B5A595857" &
        "56555454535251504F4E4D4D4C4B4A49494847464645444343424140403F3E3E3D3C3C3B3A3A393938373736363534343333" &
        "3232313130302F2F2E2E2D2D2C2C2B2B2A2A29292828282727262625252524242423232222222121212020201F1F1F1E1E1E" &
        "1D1D1D1C1C1C1B1B1B1B1A1A1A19191919181818181717171716161616151515151414141414131313131312121212121111" &
        "1111111010101010100F0F0F0F0F0F0E0E0E0E0E0E0E0D0D0D0D0D0D0D0C0C0C0C0C0C0C0C0B0B0B0B0B0B0B0B0A0A0A0A0A" &
        "0A0A0A0A09090909090909090909090808080808080808080808070707070707070707070707070606060606060606060606" &
        "0606060606050505050505050505050505050505050505040404040404040404040404040404040404040404040403030303" &
        "0303030303030303030303030303030303030303030303030303030302020202020202020202020202020202020202020000" &
        "0000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000" &
        "000000000000000000000000");
    constant C_TB : t_r16 := f_x16(
        "00FF00CD00B600A6009A009100890083007D00780073006F006B006800640061005E005C00590057005400520050004E004C" &
        "004A004900470045004400420041003F003E003C003B003A003800370036003500340033003200310030002F002E002D002C" &
        "002B002A002900280027002600260025002400230022002200210020001F001F001E001D001D001C001B001B001A00190019" &
        "0018001800170016001600150015001400140013001200120011001100100010000F000F000E000E000D000D000C000C000B" &
        "000B000B000A000A000900090008000800070007000700060006000500050005000400040003000300030002000200010001" &
        "000100000000311862ED3C1A70DD2A1350F06CCFDCF0BC290EF4F61D30CAC50CE21349E615D8C42004F4EC1F2A100AFD2C0F" &
        "4A1471E031165CE82B006ECA48EB1EEEFA0809D4B1443808E614CFE89F32022954E620072ED009FA3E11600870F04FFE4C06" &
        "58F36ECCC7FCBE1AF1E6BD2405DCBC06EA0625FA18F6050E21DEDC211E0408023F08500C68EA3C003C084BFA6FCD1FECF8E8" &
        "C73735FE30FA23FEEA11AE06BB2709E6D62520BF9E0805F6530C6CE4351E72E63E105EFA70CD07F7F5131BF1FDFAF21012FA" &
        "FA0629F00A1635E7032042E60E0E05094C0F6A0574F054035AFD54FC73CB1DF609FC010E1CFC14041B010108E906F505FFF9" &
        "F10A05E0C612FFFD00000000");

    -- which way the arcs of a tile lie: bit 1 of (x + y) (d + 3) + (x xor y) + 3 x y + d
    function f_bt(d, x, y : std_logic_vector(1 downto 0)) return std_logic is
        variable r : std_logic_vector(0 to 63);
        variable a : unsigned(5 downto 0);
        variable v : natural;
    begin
        for i in 0 to 63 loop
            v := ((((i / 4) mod 4) + (i mod 4)) * (i / 16 + 3) + to_integer(to_unsigned((i / 4) mod 4, 2) xor to_unsigned(i mod 4, 2))
                 + 3 * ((i / 4) mod 4) * (i mod 4) + i / 16) mod 4;
            if v >= 2 then
                r(i) := '1';
            else
                r(i) := '0';
            end if;
        end loop;
        a := unsigned(d) & unsigned(x) & unsigned(y);
        return r(to_integer(a));
    end function;

    -- a + b, or a - b for n = '1': one carry chain
    function f_as(a, b : unsigned; n : std_logic) return unsigned is
        variable v : unsigned(a'length downto 0);
        variable x : unsigned(b'length - 1 downto 0);
    begin
        x := b xor (b'length - 1 downto 0 => n);
        v := (a & '1') + (x & n);
        return v(a'length downto 1);
    end function;

    -- some rows of a multiplication: a + 2 u k, all bits. a = the sum so far, its low bits already gone
    function f_rows(a, u : signed; k : unsigned) return signed is
        constant n : natural := a'length;
        constant m : natural := k'length;
        variable kk  : unsigned(m - 1 downto 0);
        variable acc : signed(n - 1 downto 0);
        variable uu  : signed(n - 1 downto 0);
        variable p   : signed(n + m - 1 downto 0);
    begin
        kk  := k;
        acc := a;
        uu  := resize(u, n);
        for i in 0 to m - 1 loop
            p(i) := acc(0);
            if kk(i) = '1' then
                acc := shift_right(acc, 1) + uu;
            else
                acc := shift_right(acc, 1);
            end if;
        end loop;
        p(n + m - 1 downto m) := acc;
        return p;
    end function;

    function f_rowu(a, u : unsigned; k : unsigned) return unsigned is
        constant n : natural := a'length;
        constant m : natural := k'length;
        variable kk  : unsigned(m - 1 downto 0);
        variable acc : unsigned(n - 1 downto 0);
        variable uu  : unsigned(n - 1 downto 0);
        variable p   : unsigned(n + m - 1 downto 0);
    begin
        kk  := k;
        acc := a;
        uu  := resize(u, n);
        for i in 0 to m - 1 loop
            p(i) := acc(0);
            if kk(i) = '1' then
                acc := shift_right(acc, 1) + uu;
            else
                acc := shift_right(acc, 1);
            end if;
        end loop;
        p(n + m - 1 downto m) := acc;
        return p;
    end function;

    -- the angle a step of p_cor turns by, 4096 = a quarter turn
    type t_nat is array (natural range <>) of natural;
    constant C_AT : t_nat(0 to 10) := (2048, 1209, 639, 324, 163, 81, 41, 20, 10, 5, 3);
    -- c (2 n - c), 4 bits; n - 1 = the second knot's q_n2, c its lane
    function f_cc(n : unsigned(1 downto 0); c : unsigned(2 downto 0)) return unsigned is
        type t_u4 is array (0 to 31) of unsigned(3 downto 0);
        variable r : t_u4;
        variable k : unsigned(4 downto 0);
    begin
        for i in 0 to 31 loop
            r(i) := to_unsigned(((i mod 8) * (2 * (i / 8) + 2 + 16 - (i mod 8))) mod 16, 4);
        end loop;
        k := n & c;
        return r(to_integer(k));
    end function;
    -- outside a strand on top: black, then a shadow from half the light up to all of it. x = distance, 64 = half a tile; 15 = black, else 1/16 octave
    function f_sh(x : unsigned(7 downto 2)) return unsigned is
        type t_u4 is array (0 to 31) of unsigned(3 downto 0);
        variable r : t_u4;
        variable k : unsigned(4 downto 0);
    begin
        for i in 0 to 31 loop
            if i < 4 then
                r(i) := x"F";
            elsif i < 18 then
                r(i) := to_unsigned(18 - i, 4);
            else
                r(i) := x"0";
            end if;
        end loop;
        k := x(6 downto 2);
        if x(7) = '1' then
            return to_unsigned(0, 4);
        end if;
        return r(to_integer(k));
    end function;
    -- a strand's width; none below 64 of 256
    function f_min64(w : unsigned(8 downto 0)) return unsigned is
        variable k : std_logic;
    begin
        k := (w(7) or w(6)) and not w(8);
        return w(7 downto 0) and (7 downto 0 => k);
    end function;
    -- 27 + 1.625 a, and 5.5 c + 11 s: steps of colour in the second knot, 64 = the whole palette
    constant C_CA : t_nat(0 to 15) := (27, 29, 30, 32, 34, 35, 37, 38, 40, 42, 43, 45, 47, 48, 50, 51);
    constant C_CC : t_nat(0 to 15) := (0, 6, 11, 17, 22, 28, 33, 39, 11, 17, 22, 28, 33, 39, 44, 50);
    function f_t6(t : t_nat; a : unsigned) return unsigned is
        type t_u6 is array (0 to 15) of unsigned(5 downto 0);
        variable r : t_u6;
        variable k : unsigned(3 downto 0);
    begin
        for i in 0 to 15 loop
            r(i) := to_unsigned(t(i), 6);
        end loop;
        k := a;
        return r(to_integer(k));
    end function;

    ---------------------------------------------------------------------------
    -- The processor's program and numbers (17-bit accumulator a, 16-bit words, four clocks an instruction):
    --   ld m, add m, sub m, st m;  mul m: a = a x m / 65536 (the low 16 bits of the product: <ql);  mulq m: a = a x m / 32768 (a >= 0);
    --   shr n;  jmp, jn (a < 0), jp (a >= 0);  <name an input, >name an output;  m[x]: the index register's seven bits are or-ed into the
    --   address, [b] only bit 0, [y] the same as [x] for an index of 0 or 8.  The program is in the lower half of the memory, the numbers
    --   in the upper half.
    --
    constant C_PMA : natural := 10;
    type t_pm is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);
    --| .in  k 0                 ; K1 .. K6, -, P12, 32 a count
    --| .in  ql 6                ; the low half of the last mul's product
    --| .in  cls 8               ; the timing: 0 1080p, 1 1080i, 2 720p, 3 480p, 4 480i, 5 576p, 6 576i
    --| .in  ft 9                ; sixtieths of a second in a field: 1 or 2
    --| .in  sw 10               ; S10 S9 S8 S7 in bits 15 .. 12 (S10 = below 0)
    --| .in  tb 11               ; the tables C_TB at the index register: 0 .. 127 logs, from 128 the palettes, 21 words each
    --| .out x 8 4
    --| .out ka 8 3
    --| .out go 8 2
    --| .out fc 8 1
    --| .out dx 8 0
    --| .out tp 7 2
    --| .out tx 7 1
    --| .out tw 7 0
    --| .out c 6 4
    --| .out b 6 3
    --| .out a 6 2
    --| .out rn 6 1
    --| .out sy 6 0
    --| .out e 5 1
    --| .out d 5 0
    --| .out z2 5 2
    --| .out z3 5 3
    --|
    --| start:  ld   fc                  ; time in sixtieths of a second
    --|         add  <ft
    --|         st   fc
    --|         st   >fc
    --|         ld   bt                  ; the first 16 fields are counted
    --|         sub  c16
    --|         jp   b1
    --|         add  c17
    --|         st   bt
    --| b1:
    --|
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
    --| ; stepped knobs: nz = how many steps (0: not a stepped one), zn = the step, 0 .. nz - 1. At power-up the register of a knob with value labels holds
    --| ; the label's number and not a position: a register that is below nz counts and has not changed since the first 16 fields is taken as that number
    --|         ld   nz[x]
    --|         sub  one
    --|         jn   z5
    --|         ld   bt
    --|         sub  c16
    --|         jp   z1
    --|         ld   <k[x]
    --|         st   g0[x]
    --| z1:     ld   g0[x]
    --|         jn   z3
    --|         sub  <k[x]
    --|         jn   z2
    --|         sub  one
    --|         jp   z2
    --|         ld   <k[x]
    --|         shr  5
    --|         sub  nz[x]
    --|         jp   z3
    --|         add  nz[x]
    --|         jmp  z4
    --| z2:     ld   mone
    --|         st   g0[x]
    --| z3:     ld   h[x]
    --|         mulq nz[x]
    --| z4:     st   zn[x]
    --| z5:     ld   xv
    --|         sub  one
    --|         jp   hold
    --|
    --| ; the zoom, 4.3 octaves of P12 (l): nn = 20165 x 2^-l, a pixel's step in 2^-21 of a tile; s8 = 832 x 2^l, eight times a tile's pixels
    --|         st   rs
    --|         ld   c20165
    --|         st   kk
    --|         ld   e+7
    --|         jmp  pow
    --| po1:    st   nn
    --|         ld   zero
    --|         st   rs
    --|         ld   c16387
    --|         st   kk
    --|         ld   c7fff
    --|         sub  e+7
    --| ; r = kk x 2^(-4.3 a), a in 1/32768: whole octaves to the index register, the rest by a cubic that ends at exactly a half
    --| pow:    mulq c17613
    --|         mul  c16
    --|         st   >x
    --|         ld   <ql
    --|         shr  1
    --|         jp   po2
    --|         sub  cmin
    --| po2:    st   g
    --|         mulq p3
    --|         st   t
    --|         ld   p2
    --|         sub  t
    --|         mulq g
    --|         st   t
    --|         ld   p1
    --|         sub  t
    --|         mulq g
    --|         st   t
    --|         ld   c7fff
    --|         sub  t
    --|         mulq kk
    --|         mulq pw[x]
    --|         st   s8
    --|         ld   rs
    --|         jn   po3
    --|         jmp  po4
    --| po3:    ld   s8
    --|         jmp  po1
    --| po4:
    --|
    --| ; upright (S7) or on the diagonal, x .7071; hs = a pixel's step, hs+1 = half a line's
    --|         ld   <sw
    --|         mul  c8
    --|         ld   <ql
    --|         st   s7                  ; below 0: upright
    --|         jn   st1
    --|         ld   nn
    --|         mulq c23170
    --|         st   nn
    --| st1:    ld   one
    --| st2:    st   xv
    --|         st   >x
    --|         ld   ofs[b]
    --|         add  <cls
    --|         st   >x
    --|         ld   nn
    --|         mul  mi[x]
    --|         ld   <ql
    --|         st   t
    --|         ld   nn
    --|         mulq mf[x]
    --|         add  t
    --|         st   t
    --|         ld   xv
    --|         st   >x
    --|         ld   t
    --|         st   hs[b]
    --|         ld   xv
    --|         sub  one
    --|         jp   st2
    --|         ld   hs
    --|         st   >dx
    --|
    --| ; the lists the view adds up: fl at the field's start (the place in the middle, half a line back, half a picture back), ll after every line
    --| ; (a line down, a line back in two halves); x at 0, y at 8; low word, high word
    --|         ld   <cls
    --|         st   >x
    --|         ld   hs
    --|         mul  hw[x]
    --|         st   fl+3
    --|         st   ll+3
    --|         st   ll+5
    --|         st   u+1
    --|         ld   <ql
    --|         st   fl+2
    --|         st   ll+2
    --|         st   ll+4
    --|         st   u
    --|         ld   s7
    --|         jn   up1
    --|         ld   hs+1                ; on the diagonal: right = right and down, down = left and .. (y points the other way)
    --|         mul  hn[x]
    --|         st   fl+5
    --|         ld   <ql
    --|         st   fl+4
    --|         ld   hs+1
    --|         mul  c2
    --|         st   ll+1
    --|         ld   <ql
    --|         st   ll
    --|         ld   hs+1
    --|         mul  hp[x]
    --|         st   fl+13
    --|         ld   <ql
    --|         st   fl+12
    --|         ld   hs+1
    --|         mul  cm2
    --|         jmp  up2
    --| up1:    ld   zero
    --|         st   u
    --|         st   u+1
    --|         st   fl+4
    --|         st   fl+5
    --|         st   ll
    --|         st   ll+1
    --|         ld   hs+1
    --|         mul  hn[x]
    --|         st   fl+13
    --|         ld   <ql
    --|         st   fl+12
    --|         ld   hs+1
    --|         mul  c2
    --| up2:    st   ll+9
    --|         ld   <ql
    --|         st   ll+8
    --|         ld   u
    --|         st   fl+10
    --|         st   ll+10
    --|         st   ll+12
    --|         ld   u+1
    --|         st   fl+11
    --|         st   ll+11
    --|         st   ll+13
    --|
    --| ; the page drifts, slower on the screen's scale the nearer it is. pp = the place, low 15 bits and 64ths of a tile, and its step; x at 0, y at 8.
    --| ; It starts again after so many tiles that the panel (and the cloth's eight tiles) come out even
    --|         ld   e+7
    --|         mulq cd1
    --|         st   t
    --|         ld   cd0
    --|         sub  t
    --|         mul  <ft
    --|         ld   <ql
    --|         st   pp+2
    --|         mulq cd2
    --|         st   pp+10
    --|         ld   zn
    --|         st   >x
    --|         ld   lim[x]
    --|         st   lm
    --|         ld   c8
    --| dr1:    st   xv
    --|         st   >x
    --|         ld   pp[y]
    --|         add  pp+2[y]
    --|         add  cmin
    --|         jp   dr2
    --|         sub  cmin
    --|         st   pp[y]
    --|         jmp  dr3
    --| dr2:    st   pp[y]
    --|         ld   pp+1[y]
    --|         add  one
    --|         st   pp+1[y]
    --| dr3:    ld   pp[y]
    --|         st   fl[y]
    --|         ld   pp+1[y]
    --|         sub  lm
    --|         jn   dr4
    --|         st   pp+1[y]
    --| dr4:    ld   pp+1[y]
    --|         add  pp+1[y]
    --|         mul  c16384
    --|         st   fl+7[y]
    --|         ld   <ql
    --|         st   fl+6[y]
    --|         ld   xv
    --|         sub  c8
    --|         jp   dr1
    --|
    --| ; design and breaks
    --|         ld   e+1
    --|         mulq c5
    --|         mul  c32
    --|         ld   <ql
    --|         st   t
    --|         ld   e+1
    --|         mulq c17
    --|         add  t
    --|         mul  c16
    --|         ld   <ql
    --|         add  zn
    --|         st   >a
    --| ; widths: w = the ribbon's, w2 = a strand's in it (32768 = half a tile); how many tiles of the second knot go into one of the page's,
    --| ; and of the third into one of the second: rounded n2 / w, n3 / w2
    --|         ld   e+3
    --|         mulq c14418
    --|         add  c13763
    --|         st   w
    --|         shr  3
    --|         st   fu
    --|         shr  1
    --|         st   fv
    --|         ld   zn+2
    --|         add  one
    --|         mul  c4096
    --|         ld   <ql
    --|         add  fv
    --|         st   fv
    --|         ld   e+3
    --|         mulq c5898
    --|         st   t
    --|         ld   c24248
    --|         sub  t
    --|         st   w2
    --|         shr  3
    --|         st   fu+1
    --|         shr  1
    --|         st   fv+1
    --|         ld   c4096
    --|         st   n3
    --|         ld   zn+2
    --|         sub  one
    --|         jp   nu1
    --|         ld   c8192
    --|         st   n3
    --| nu1:    ld   n3
    --|         add  fv+1
    --|         st   fv+1
    --|         ld   mone
    --|         st   fm
    --|         st   fm+1
    --|         ld   one
    --| nu2:    st   xv
    --|         st   >x
    --| nu3:    ld   fm[b]
    --|         add  one
    --|         st   fm[b]
    --|         ld   fv[b]
    --|         sub  fu[b]
    --|         st   fv[b]
    --|         jp   nu3
    --|         ld   xv
    --|         sub  one
    --|         jp   nu2
    --| ; light -> width, 16384 = 1: wa + wb x (0 .. 1), at most .92; w1 = the widest a ribbon gets
    --|         ld   w
    --|         sub  c2621
    --|         mulq e+5
    --|         st   t
    --|         ld   w
    --|         sub  t
    --|         shr  1
    --|         st   wa
    --|         ld   w
    --|         mulq c11305
    --|         add  w
    --|         sub  c2621
    --|         mul  e+5
    --|         st   wb
    --|         add  wa
    --|         sub  c15073
    --|         jn   wm1
    --|         ld   zero
    --| wm1:    add  c15073
    --|         st   w1
    --|         ld   w1                  ; (its width in 64ths too: the camera's light goes by it)
    --|         shr  8
    --|         mul  c8
    --|         ld   <ql
    --|         add  zn+2
    --|         mul  c8
    --|         ld   <ql
    --|         add  fm+1
    --|         mul  c16
    --|         ld   <ql
    --|         add  fm
    --|         st   >b
    --| ; how far the second and the third knot have come out in the widest ribbon: cl = second, +1 = third, +2 = its rim (0 .. 32767); s28 = 8 x a
    --| ; lattice step of the second
    --|         ld   <sw
    --|         mul  c2
    --|         ld   <ql
    --|         st   s9                  ; below 0: flat
    --|         jn   fa1
    --|         ld   zn+2
    --|         jmp  fa2
    --| fa1:    ld   zn+2
    --|         add  c4
    --| fa2:    st   >x
    --|         ld   s8                  ; how fast the third comes out: 8/34 of a full strand's pixels, in the upper byte
    --|         mulq is[x]
    --|         mulq w2
    --|         mulq c964
    --|         mul  c256
    --|         ld   <ql
    --|         st   f3
    --|         ld   w1
    --|         mul  s8
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   cl
    --|         mulq is[x]
    --|         st   s28
    --|         mulq w2
    --|         st   cl+1
    --|         st   cl+2
    --|         ld   c2
    --| cl1:    st   xv
    --|         st   >x
    --|         ld   cl[x]
    --|         sub  clo[x]
    --|         jp   cl2
    --|         ld   zero
    --|         jmp  cl4
    --| cl2:    sub  chi[x]
    --|         jn   cl3
    --|         ld   c7fff
    --|         jmp  cl4
    --| cl3:    add  chi[x]
    --|         mul  cks[x]
    --|         ld   <ql
    --| cl4:    st   cl[x]
    --|         ld   xv
    --|         sub  one
    --|         jp   cl1
    --| ; in 256ths: z2 = the width (76 units) below which the second knot comes out less and less, z3 = the third's, about 2 n2 times that, neither above
    --| ; the widest there is
    --|         st   rs
    --|         ld   s8
    --|         st   de
    --|         ld   c608
    --|         jmp  div
    --| di1:    st   t
    --|         ld   w1
    --|         shr  6
    --|         st   wl
    --|         ld   t
    --|         sub  wl
    --|         jn   zz1
    --|         ld   zero
    --| zz1:    add  wl
    --|         st   >z2
    --|         ld   t
    --|         mul  zn+2
    --|         ld   <ql
    --|         add  t
    --|         st   t
    --|         add  t
    --|         sub  wl
    --|         jn   zz2
    --|         ld   zero
    --| zz2:    add  wl
    --|         add  f3
    --|         st   >z3
    --| ; the rim of the second knot's strands: .12 of w2, at least four pixels
    --|         ld   zero
    --|         st   rim
    --|         ld   s9
    --|         jn   ri2
    --|         ld   cl+2
    --|         sub  one
    --|         jn   ri2
    --|         ld   s28
    --|         st   de
    --|         ld   zero
    --|         st   rs
    --|         ld   c32
    --|         jmp  div
    --| di2:    mul  c128
    --|         ld   <ql
    --|         st   t
    --|         ld   w2
    --|         mulq c3932
    --|         sub  t
    --|         jp   ri1
    --|         ld   zero
    --| ri1:    add  t
    --|         mulq cl+2
    --|         st   rim
    --| ri2:    ld   cl
    --|         mulq c24575
    --|         add  c8192
    --|         mulq w2
    --|         shr  7
    --|         st   w2b
    --|         mul  c256
    --|         ld   <ql
    --|         add  w2b
    --|         st   t
    --|         ld   rim
    --|         shr  7
    --|         st   u
    --|         ld   t
    --|         sub  u
    --|         st   >c
    --|         ld   rim
    --|         shr  9
    --|         st   u
    --|         ld   s8                  ; how fast the second comes out: 4/46 of a tile's pixels, in the upper byte
    --|         mulq c356
    --|         mul  c256
    --|         ld   <ql
    --|         add  w2b
    --|         sub  u
    --|         st   >d
    --| ; the third knot: its strands' width, and the scale from the place across a strand to its lattice
    --|         ld   w2
    --|         shr  1
    --|         st   t
    --|         ld   rim
    --|         shr  2
    --|         add  rim
    --|         sub  t
    --|         jn   th1
    --|         ld   zero
    --| th1:    add  t
    --|         st   t
    --|         ld   w2
    --|         sub  t
    --|         st   de
    --|         ld   one
    --|         st   rs
    --|         ld   n3
    --|         jmp  div
    --| di3:    st   u
    --|         ld   cl+1                ; .66 x (.38 .. 1), or none
    --|         sub  one
    --|         jn   th2
    --|         mulq c13409
    --|         add  c8218
    --|         shr  7
    --|         mul  c256
    --|         ld   <ql
    --|         jmp  th3
    --| th2:    ld   zero
    --| th3:    add  u
    --|         st   >e
    --| ; the colours run (S10: faster), the cloth sways
    --|         ld   zn
    --|         st   >x
    --|         ld   <sw
    --|         jn   rn1
    --|         ld   c33
    --|         jmp  rn2
    --| rn1:    ld   c175
    --| rn2:    mul  <ft
    --|         ld   <ql
    --|         add  run
    --|         st   run
    --|         add  rn0[x]
    --|         st   >rn
    --|         ld   c61
    --|         mul  <ft
    --|         ld   <ql
    --|         add  swt
    --|         st   swt
    --|         st   >sy
    --|         st   >go                 ; the view's numbers are all there: the field's start is added up
    --|
    --| ; what the tables below are made of. A shade table's part: v = its first value, d = its first step, dd = the step of the step
    --|         ld   cl
    --|         mulq cl
    --|         st   t
    --|         mulq c5120
    --|         st   u
    --|         ld   cl+1
    --|         mulq cl+1
    --|         st   g
    --|         ld   s9
    --|         jp   ta1
    --|         ld   zero
    --|         st   t
    --|         st   g
    --| ta1:    ld   t
    --|         mulq c29184
    --|         st   sv+7
    --|         add  u
    --|         st   sv+8
    --|         ld   cl+1
    --|         mulq cl+1
    --|         mulq c10752
    --|         st   u
    --|         ld   g
    --|         mulq c25856
    --|         st   sv+11
    --|         add  u
    --|         st   sv+12
    --|         ld   e+3
    --|         mulq c5
    --|         add  c5
    --|         st   sd+11
    --|         st   sd+12
    --|         st   se+11
    --|         st   se+12
    --|         ld   cl+1
    --|         mulq c18
    --|         st   t
    --|         ld   c28
    --|         sub  t
    --|         st   sd+13
    --|         st   se+13
    --| ; the tables, a few of 36 pieces a field in turn: 0 .. 6 light -> width, 7 .. 14 the shades of the layers, 15 .. 35 the palette
    --|         ld   <cls
    --|         st   >x
    --|         ld   nu[x]
    --| un1:    st   nn
    --|         ld   un
    --|         sub  one
    --|         jp   un2
    --|         ld   c35
    --| un2:    st   un
    --|         st   >x
    --|         sub  c15
    --|         jp   pa0
    --|         ld   sa[x]
    --|         st   >ka
    --|         shr  9
    --|         st   g
    --|         ld   sv[x]
    --|         st   u
    --|         ld   sd[x]
    --|         st   u+1
    --|         ld   un
    --|         sub  c7
    --|         jp   sh1
    --| wi1:    ld   u
    --|         mulq wb
    --|         add  wa
    --|         sub  c15073
    --|         jn   wi2
    --|         ld   zero
    --| wi2:    add  c15073
    --|         st   >tw
    --|         ld   u
    --|         add  u+1
    --|         st   u
    --|         ld   u+1
    --|         add  se[x]
    --|         st   u+1
    --|         ld   g
    --|         sub  one
    --|         st   g
    --|         jp   wi1
    --|         jmp  un9
    --| sh1:    ld   u
    --|         st   >tx
    --|         add  u+1
    --|         st   u
    --|         ld   u+1
    --|         add  se[x]
    --|         st   u+1
    --|         ld   g
    --|         sub  one
    --|         st   g
    --|         jp   sh1
    --|         jmp  un9
    --| ; a colour and the way to the next (or rim and ground) in light, U or V: 32 steps of a straight line, each through the table of logs
    --| pa0:    st   t
    --|         mul  c9363               ; (a seventh)
    --|         add  t
    --|         mul  c32
    --|         ld   <ql
    --|         st   >ka
    --|         ld   zn+4
    --|         mul  c21
    --|         ld   <ql
    --|         add  t
    --|         add  c128
    --|         st   >x
    --|         ld   <tb
    --|         mul  c256
    --|         ld   <ql
    --|         shr  8
    --|         st   u+1
    --|         ld   <tb
    --|         shr  8
    --|         mul  c16
    --|         ld   <ql
    --|         add  c8
    --|         sub  u+1
    --|         st   u
    --|         ld   c31
    --|         st   g
    --| pa4:    ld   u
    --|         add  u+1
    --|         st   u
    --|         shr  4
    --|         jn   pa5
    --|         st   >x
    --|         ld   <tb
    --|         jmp  pa6
    --| pa5:    st   t
    --|         ld   mone
    --|         sub  t
    --|         st   >x
    --|         ld   <tb
    --|         add  c256
    --| pa6:    st   >tp
    --|         ld   g
    --|         sub  one
    --|         st   g
    --|         jp   pa4
    --| un9:    ld   nn
    --|         sub  one
    --|         jp   un1
    --| halt:   jmp  halt
    --|
    --| ; u / de in 1/256, u below de
    --| div:    st   u
    --|         ld   one
    --|         st   r
    --| dv1:    ld   u
    --|         add  u
    --|         sub  de
    --|         jn   dv2
    --|         st   u
    --|         ld   r
    --|         add  r
    --|         add  one
    --|         jmp  dv3
    --| dv2:    add  de
    --|         st   u
    --|         ld   r
    --|         add  r
    --| dv3:    st   r
    --|         sub  c256
    --|         jn   dv1
    --|         st   t
    --|         ld   rs
    --|         jn   dva
    --|         sub  one
    --|         jn   dvb
    --|         ld   t
    --|         jmp  di3
    --| dva:    ld   t
    --|         jmp  di1
    --| dvb:    ld   t
    --|         jmp  di2
    --|
    --| .data
    --| one:    1
    --| mone:   -1
    --| cmin:   -32768
    --| c7fff:  32767
    --| zero:   0
    --| c2:     2
    --| cm2:    -2
    --| c4:     4
    --| c5:     5
    --| c7:     7
    --| c8:     8
    --| c15:    15
    --| c16:    16
    --| c17:    17
    --| c18:    18
    --| c21:    21
    --| c9363:  9363
    --| w1:     0
    --| c28:    28
    --| c35:    35
    --| c16384: 16384
    --| c16387: 16387
    --| c17613: 17613
    --| c20165: 20165
    --| c23170: 23170
    --| c24248: 24248
    --| c24575: 24575
    --| c25856: 25856
    --| c29184: 29184
    --| p1:     22659            ; 2^-g = 1 - p1 g + p2 g g - p3 g g g
    --| p2:     7491
    --| p3:     1216
    --| cd0:    4194             ; the drift: 2^-21 of a tile in a sixtieth
    --| cd1:    2768
    --| cd2:    12452
    --| fc:     0
    --| bt:     0
    --| xv:     0
    --| t:      0
    --| g:      0
    --| s8:     0
    --| w:      0
    --| w2:     0
    --| f3:     0
    --| rim:    0
    --| w2b:    0
    --| wa:     0
    --| wb:     0
    --| run:    0
    --| swt:    0
    --| un:     0
    --| .align 2
    --| u:      0, 0
    --| hs:     0, 0
    --| ofs:    0, 8
    --| fu:     0, 0
    --| fv:     0, 0
    --| fm:     0, 0
    --| .align 4
    --| cl:     0, 0, 0, 0
    --| clo:    240, 208, 72, 0
    --| chi:    368, 256, 72, 0
    --| cks:    89, 127, 455, 0
    --| .align 8
    --| h:      17664, 8192, 19648, 22912, 2624, 32736, 0, 8192
    --| e:      17664, 8192, 19648, 22912, 2624, 32736, 0, 8192
    --| nz:     12, 0, 4, 0, 6, 0, 0, 0
    --| zn:     0                ; (the places of the knobs without steps hold other numbers)
    --| r:      0
    --|         0
    --| rs:     0
    --|         0
    --| kk:     0
    --| nn:     0
    --| s28:    0
    --| g0:     0
    --| s7:     0
    --|         0
    --| s9:     0
    --|         0
    --| lm:     0
    --| n3:     0
    --| de:     1
    --| is:     19406, 9703, 6469, 4852, 23170, 11585, 7723, 5793   ; .5922 / n2 (flat: .7071 / n2)
    --| hw:     -960, -960, -640, -360, -360, -360, -360      ; by timing: half a line, its pixels; the lines of a field; pieces of table a field
    --| c61:    61
    --| hn:     -1080, -540, -720, -480, -240, -576, -288
    --| c608:   608
    --| hp:     1080, 540, 720, 480, 240, 576, 288
    --| c128:   128
    --| nu:     19, 7, 8, 5, 1, 5, 1
    --| c175:   175
    --| pw:     32767, 16384, 8192, 4096, 2048
    --| c11305: 11305
    --| c13409: 13409
    --| c13763: 13763
    --| .align 16
    --| mi:     1, 1, 1, 2, 2, 2, 2 ; units of the 1080-line picture in a pixel; and, from 8, half of those in a line
    --| c964:   964
    --|         0, 1, 0, 1, 2, 0, 1
    --| c256:   256
    --| mf:     0, 0, 16384, 0, 0, 0, 0
    --| c14418: 14418
    --|         16384, 0, 24576, 4096, 8192, 30720, 28672
    --| c15073: 15073
    --| pp:     0                ; x: low 15 bits, 64ths of a tile, step
    --| xhi:    32
    --|         0
    --| wl:     0
    --|         0, 0, 0, 0
    --| ylo:    0                ; y
    --| yhi:    32
    --|         0, 0, 0, 0, 0, 0
    --| lim:    512, 1536, 512, 2560, 512, 1536, 512, 2560, 512, 2560, 1536, 3584
    --| c2621:  2621
    --| c3932:  3932
    --| c4096:  4096
    --| c5120:  5120
    --| rn0:    3584, 4608, 6144, 3584, 4608, 6144, 3584, 4608, 6144, 3584, 4608, 6144
    --| c5898:  5898
    --| c8192:  8192
    --| c10752: 10752
    --| c8218:  8218
    --| ; the pieces: how many less one x 512 + the first place; first value, first step, the step's step
    --| sa:     13312, 20507, 20036, 20588, 20117, 16573, 17118, 32320, 32384, 27840, 4343, 32512, 32576, 32640, 1472
    --| c33:    33
    --| sv:     0, 0, 4182, 16362, 28744, 32724, 32724, 0, 0, 11411, 22735, 0, 0, 0, 0
    --| c356:   356
    --| sd:     0, 2, 207, 402, 197, 0, 0, 3, 3, -713, 552, 7, 7, 10, 1024
    --| c32:    32
    --| se:     0, 5, 5, -5, -5, 0, 0, 3, 3, 23, 23, 7, 7, 10, 13824
    --| c31:    31
    --| .org 480
    --| fl:     0, 1536, 0, 0, 0, 0, 0, 0, 0, 1536, 0, 0, 0, 0, 0, 0
    --| ll:     0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
    --
    signal r_pm : t_pm := (
        -- <<<
        x"00C0",  -- 000 start  ld   fc                  ; time in sixtieths of a second
        x"1209",  -- 001        add  <ft
        x"80C0",  -- 002        st   fc
        x"8302",  -- 003        st   >fc
        x"00C1",  -- 004        ld   bt                  ; the first 16 fields are counted
        x"30A9",  -- 005        sub  c16
        x"E009",  -- 006        jp   b1
        x"10AA",  -- 007        add  c17
        x"80C1",  -- 008        st   bt
        x"00A6",  -- 009 b1     ld   c7
        x"80C2",  -- 010 hold   st   xv
        x"8310",  -- 011        st   >x
        x"0E00",  -- 012        ld   <k[x]
        x"3CF0",  -- 013        sub  h[x]
        x"3137",  -- 014        sub  c128
        x"E012",  -- 015        jp   ho1
        x"115F",  -- 016        add  c256
        x"E014",  -- 017        jp   ho2
        x"0E00",  -- 018 ho1    ld   <k[x]
        x"8CF0",  -- 019        st   h[x]
        x"0CF0",  -- 020 ho2    ld   h[x]
        x"3CF8",  -- 021        sub  e[x]
        x"5006",  -- 022        shr  3
        x"1CF8",  -- 023        add  e[x]
        x"8CF8",  -- 024        st   e[x]
        x"0D00",  -- 025        ld   nz[x]
        x"309D",  -- 026        sub  one
        x"D032",  -- 027        jn   z5
        x"00C1",  -- 028        ld   bt
        x"30A9",  -- 029        sub  c16
        x"E021",  -- 030        jp   z1
        x"0E00",  -- 031        ld   <k[x]
        x"8D10",  -- 032        st   g0[x]
        x"0D10",  -- 033 z1     ld   g0[x]
        x"D02F",  -- 034        jn   z3
        x"3E00",  -- 035        sub  <k[x]
        x"D02D",  -- 036        jn   z2
        x"309D",  -- 037        sub  one
        x"E02D",  -- 038        jp   z2
        x"0E00",  -- 039        ld   <k[x]
        x"500A",  -- 040        shr  5
        x"3D00",  -- 041        sub  nz[x]
        x"E02F",  -- 042        jp   z3
        x"1D00",  -- 043        add  nz[x]
        x"C031",  -- 044        jmp  z4
        x"009E",  -- 045 z2     ld   mone
        x"8D10",  -- 046        st   g0[x]
        x"0CF0",  -- 047 z3     ld   h[x]
        x"6D00",  -- 048        mulq nz[x]
        x"8D08",  -- 049 z4     st   zn[x]
        x"00C2",  -- 050 z5     ld   xv
        x"309D",  -- 051        sub  one
        x"E00A",  -- 052        jp   hold
        x"810B",  -- 053        st   rs
        x"00B4",  -- 054        ld   c20165
        x"810D",  -- 055        st   kk
        x"00FF",  -- 056        ld   e+7
        x"C041",  -- 057        jmp  pow
        x"810E",  -- 058 po1    st   nn
        x"00A1",  -- 059        ld   zero
        x"810B",  -- 060        st   rs
        x"00B2",  -- 061        ld   c16387
        x"810D",  -- 062        st   kk
        x"00A0",  -- 063        ld   c7fff
        x"30FF",  -- 064        sub  e+7
        x"60B3",  -- 065 pow    mulq c17613
        x"40A9",  -- 066        mul  c16
        x"8310",  -- 067        st   >x
        x"0206",  -- 068        ld   <ql
        x"5002",  -- 069        shr  1
        x"E048",  -- 070        jp   po2
        x"309F",  -- 071        sub  cmin
        x"80C4",  -- 072 po2    st   g
        x"60BC",  -- 073        mulq p3
        x"80C3",  -- 074        st   t
        x"00BB",  -- 075        ld   p2
        x"30C3",  -- 076        sub  t
        x"60C4",  -- 077        mulq g
        x"80C3",  -- 078        st   t
        x"00BA",  -- 079        ld   p1
        x"30C3",  -- 080        sub  t
        x"60C4",  -- 081        mulq g
        x"80C3",  -- 082        st   t
        x"00A0",  -- 083        ld   c7fff
        x"30C3",  -- 084        sub  t
        x"610D",  -- 085        mulq kk
        x"6D40",  -- 086        mulq pw[x]
        x"80C5",  -- 087        st   s8
        x"010B",  -- 088        ld   rs
        x"D05B",  -- 089        jn   po3
        x"C05D",  -- 090        jmp  po4
        x"00C5",  -- 091 po3    ld   s8
        x"C03A",  -- 092        jmp  po1
        x"020A",  -- 093 po4    ld   <sw
        x"40A7",  -- 094        mul  c8
        x"0206",  -- 095        ld   <ql
        x"8111",  -- 096        st   s7                  ; below 0: upright
        x"D065",  -- 097        jn   st1
        x"010E",  -- 098        ld   nn
        x"60B5",  -- 099        mulq c23170
        x"810E",  -- 100        st   nn
        x"009D",  -- 101 st1    ld   one
        x"80C2",  -- 102 st2    st   xv
        x"8310",  -- 103        st   >x
        x"04D4",  -- 104        ld   ofs[b]
        x"1208",  -- 105        add  <cls
        x"8310",  -- 106        st   >x
        x"010E",  -- 107        ld   nn
        x"4D50",  -- 108        mul  mi[x]
        x"0206",  -- 109        ld   <ql
        x"80C3",  -- 110        st   t
        x"010E",  -- 111        ld   nn
        x"6D60",  -- 112        mulq mf[x]
        x"10C3",  -- 113        add  t
        x"80C3",  -- 114        st   t
        x"00C2",  -- 115        ld   xv
        x"8310",  -- 116        st   >x
        x"00C3",  -- 117        ld   t
        x"84D2",  -- 118        st   hs[b]
        x"00C2",  -- 119        ld   xv
        x"309D",  -- 120        sub  one
        x"E066",  -- 121        jp   st2
        x"00D2",  -- 122        ld   hs
        x"8301",  -- 123        st   >dx
        x"0208",  -- 124        ld   <cls
        x"8310",  -- 125        st   >x
        x"00D2",  -- 126        ld   hs
        x"4D20",  -- 127        mul  hw[x]
        x"81E3",  -- 128        st   fl+3
        x"81F3",  -- 129        st   ll+3
        x"81F5",  -- 130        st   ll+5
        x"80D1",  -- 131        st   u+1
        x"0206",  -- 132        ld   <ql
        x"81E2",  -- 133        st   fl+2
        x"81F2",  -- 134        st   ll+2
        x"81F4",  -- 135        st   ll+4
        x"80D0",  -- 136        st   u
        x"0111",  -- 137        ld   s7
        x"D09D",  -- 138        jn   up1
        x"00D3",  -- 139        ld   hs+1                ; on the diagonal: right = right and down, down = left and .. (y points the other way)
        x"4D28",  -- 140        mul  hn[x]
        x"81E5",  -- 141        st   fl+5
        x"0206",  -- 142        ld   <ql
        x"81E4",  -- 143        st   fl+4
        x"00D3",  -- 144        ld   hs+1
        x"40A2",  -- 145        mul  c2
        x"81F1",  -- 146        st   ll+1
        x"0206",  -- 147        ld   <ql
        x"81F0",  -- 148        st   ll
        x"00D3",  -- 149        ld   hs+1
        x"4D30",  -- 150        mul  hp[x]
        x"81ED",  -- 151        st   fl+13
        x"0206",  -- 152        ld   <ql
        x"81EC",  -- 153        st   fl+12
        x"00D3",  -- 154        ld   hs+1
        x"40A3",  -- 155        mul  cm2
        x"C0AB",  -- 156        jmp  up2
        x"00A1",  -- 157 up1    ld   zero
        x"80D0",  -- 158        st   u
        x"80D1",  -- 159        st   u+1
        x"81E4",  -- 160        st   fl+4
        x"81E5",  -- 161        st   fl+5
        x"81F0",  -- 162        st   ll
        x"81F1",  -- 163        st   ll+1
        x"00D3",  -- 164        ld   hs+1
        x"4D28",  -- 165        mul  hn[x]
        x"81ED",  -- 166        st   fl+13
        x"0206",  -- 167        ld   <ql
        x"81EC",  -- 168        st   fl+12
        x"00D3",  -- 169        ld   hs+1
        x"40A2",  -- 170        mul  c2
        x"81F9",  -- 171 up2    st   ll+9
        x"0206",  -- 172        ld   <ql
        x"81F8",  -- 173        st   ll+8
        x"00D0",  -- 174        ld   u
        x"81EA",  -- 175        st   fl+10
        x"81FA",  -- 176        st   ll+10
        x"81FC",  -- 177        st   ll+12
        x"00D1",  -- 178        ld   u+1
        x"81EB",  -- 179        st   fl+11
        x"81FB",  -- 180        st   ll+11
        x"81FD",  -- 181        st   ll+13
        x"00FF",  -- 182        ld   e+7
        x"60BE",  -- 183        mulq cd1
        x"80C3",  -- 184        st   t
        x"00BD",  -- 185        ld   cd0
        x"30C3",  -- 186        sub  t
        x"4209",  -- 187        mul  <ft
        x"0206",  -- 188        ld   <ql
        x"8172",  -- 189        st   pp+2
        x"60BF",  -- 190        mulq cd2
        x"817A",  -- 191        st   pp+10
        x"0108",  -- 192        ld   zn
        x"8310",  -- 193        st   >x
        x"0D80",  -- 194        ld   lim[x]
        x"8115",  -- 195        st   lm
        x"00A7",  -- 196        ld   c8
        x"80C2",  -- 197 dr1    st   xv
        x"8310",  -- 198        st   >x
        x"0D70",  -- 199        ld   pp[y]
        x"1D72",  -- 200        add  pp+2[y]
        x"109F",  -- 201        add  cmin
        x"E0CE",  -- 202        jp   dr2
        x"309F",  -- 203        sub  cmin
        x"8D70",  -- 204        st   pp[y]
        x"C0D2",  -- 205        jmp  dr3
        x"8D70",  -- 206 dr2    st   pp[y]
        x"0D71",  -- 207        ld   pp+1[y]
        x"109D",  -- 208        add  one
        x"8D71",  -- 209        st   pp+1[y]
        x"0D70",  -- 210 dr3    ld   pp[y]
        x"8DE0",  -- 211        st   fl[y]
        x"0D71",  -- 212        ld   pp+1[y]
        x"3115",  -- 213        sub  lm
        x"D0D8",  -- 214        jn   dr4
        x"8D71",  -- 215        st   pp+1[y]
        x"0D71",  -- 216 dr4    ld   pp+1[y]
        x"1D71",  -- 217        add  pp+1[y]
        x"40B1",  -- 218        mul  c16384
        x"8DE7",  -- 219        st   fl+7[y]
        x"0206",  -- 220        ld   <ql
        x"8DE6",  -- 221        st   fl+6[y]
        x"00C2",  -- 222        ld   xv
        x"30A7",  -- 223        sub  c8
        x"E0C5",  -- 224        jp   dr1
        x"00F9",  -- 225        ld   e+1
        x"60A5",  -- 226        mulq c5
        x"41CF",  -- 227        mul  c32
        x"0206",  -- 228        ld   <ql
        x"80C3",  -- 229        st   t
        x"00F9",  -- 230        ld   e+1
        x"60AA",  -- 231        mulq c17
        x"10C3",  -- 232        add  t
        x"40A9",  -- 233        mul  c16
        x"0206",  -- 234        ld   <ql
        x"1108",  -- 235        add  zn
        x"8244",  -- 236        st   >a
        x"00FB",  -- 237        ld   e+3
        x"6167",  -- 238        mulq c14418
        x"1147",  -- 239        add  c13763
        x"80C6",  -- 240        st   w
        x"5006",  -- 241        shr  3
        x"80D6",  -- 242        st   fu
        x"5002",  -- 243        shr  1
        x"80D8",  -- 244        st   fv
        x"010A",  -- 245        ld   zn+2
        x"109D",  -- 246        add  one
        x"418E",  -- 247        mul  c4096
        x"0206",  -- 248        ld   <ql
        x"10D8",  -- 249        add  fv
        x"80D8",  -- 250        st   fv
        x"00FB",  -- 251        ld   e+3
        x"619C",  -- 252        mulq c5898
        x"80C3",  -- 253        st   t
        x"00B6",  -- 254        ld   c24248
        x"30C3",  -- 255        sub  t
        x"80C7",  -- 256        st   w2
        x"5006",  -- 257        shr  3
        x"80D7",  -- 258        st   fu+1
        x"5002",  -- 259        shr  1
        x"80D9",  -- 260        st   fv+1
        x"018E",  -- 261        ld   c4096
        x"8116",  -- 262        st   n3
        x"010A",  -- 263        ld   zn+2
        x"309D",  -- 264        sub  one
        x"E10C",  -- 265        jp   nu1
        x"019D",  -- 266        ld   c8192
        x"8116",  -- 267        st   n3
        x"0116",  -- 268 nu1    ld   n3
        x"10D9",  -- 269        add  fv+1
        x"80D9",  -- 270        st   fv+1
        x"009E",  -- 271        ld   mone
        x"80DA",  -- 272        st   fm
        x"80DB",  -- 273        st   fm+1
        x"009D",  -- 274        ld   one
        x"80C2",  -- 275 nu2    st   xv
        x"8310",  -- 276        st   >x
        x"04DA",  -- 277 nu3    ld   fm[b]
        x"109D",  -- 278        add  one
        x"84DA",  -- 279        st   fm[b]
        x"04D8",  -- 280        ld   fv[b]
        x"34D6",  -- 281        sub  fu[b]
        x"84D8",  -- 282        st   fv[b]
        x"E115",  -- 283        jp   nu3
        x"00C2",  -- 284        ld   xv
        x"309D",  -- 285        sub  one
        x"E113",  -- 286        jp   nu2
        x"00C6",  -- 287        ld   w
        x"318C",  -- 288        sub  c2621
        x"60FD",  -- 289        mulq e+5
        x"80C3",  -- 290        st   t
        x"00C6",  -- 291        ld   w
        x"30C3",  -- 292        sub  t
        x"5002",  -- 293        shr  1
        x"80CB",  -- 294        st   wa
        x"00C6",  -- 295        ld   w
        x"6145",  -- 296        mulq c11305
        x"10C6",  -- 297        add  w
        x"318C",  -- 298        sub  c2621
        x"40FD",  -- 299        mul  e+5
        x"80CC",  -- 300        st   wb
        x"10CB",  -- 301        add  wa
        x"316F",  -- 302        sub  c15073
        x"D131",  -- 303        jn   wm1
        x"00A1",  -- 304        ld   zero
        x"116F",  -- 305 wm1    add  c15073
        x"80AE",  -- 306        st   w1
        x"00AE",  -- 307        ld   w1                  ; (its width in 64ths too: the camera's light goes by it)
        x"5010",  -- 308        shr  8
        x"40A7",  -- 309        mul  c8
        x"0206",  -- 310        ld   <ql
        x"110A",  -- 311        add  zn+2
        x"40A7",  -- 312        mul  c8
        x"0206",  -- 313        ld   <ql
        x"10DB",  -- 314        add  fm+1
        x"40A9",  -- 315        mul  c16
        x"0206",  -- 316        ld   <ql
        x"10DA",  -- 317        add  fm
        x"8248",  -- 318        st   >b
        x"020A",  -- 319        ld   <sw
        x"40A2",  -- 320        mul  c2
        x"0206",  -- 321        ld   <ql
        x"8113",  -- 322        st   s9                  ; below 0: flat
        x"D146",  -- 323        jn   fa1
        x"010A",  -- 324        ld   zn+2
        x"C148",  -- 325        jmp  fa2
        x"010A",  -- 326 fa1    ld   zn+2
        x"10A4",  -- 327        add  c4
        x"8310",  -- 328 fa2    st   >x
        x"00C5",  -- 329        ld   s8                  ; how fast the third comes out: 8/34 of a full strand's pixels, in the upper byte
        x"6D18",  -- 330        mulq is[x]
        x"60C7",  -- 331        mulq w2
        x"6157",  -- 332        mulq c964
        x"415F",  -- 333        mul  c256
        x"0206",  -- 334        ld   <ql
        x"80C8",  -- 335        st   f3
        x"00AE",  -- 336        ld   w1
        x"40C5",  -- 337        mul  s8
        x"80C3",  -- 338        st   t
        x"10C3",  -- 339        add  t
        x"80C3",  -- 340        st   t
        x"10C3",  -- 341        add  t
        x"80DC",  -- 342        st   cl
        x"6D18",  -- 343        mulq is[x]
        x"810F",  -- 344        st   s28
        x"60C7",  -- 345        mulq w2
        x"80DD",  -- 346        st   cl+1
        x"80DE",  -- 347        st   cl+2
        x"00A2",  -- 348        ld   c2
        x"80C2",  -- 349 cl1    st   xv
        x"8310",  -- 350        st   >x
        x"0CDC",  -- 351        ld   cl[x]
        x"3CE0",  -- 352        sub  clo[x]
        x"E164",  -- 353        jp   cl2
        x"00A1",  -- 354        ld   zero
        x"C16B",  -- 355        jmp  cl4
        x"3CE4",  -- 356 cl2    sub  chi[x]
        x"D168",  -- 357        jn   cl3
        x"00A0",  -- 358        ld   c7fff
        x"C16B",  -- 359        jmp  cl4
        x"1CE4",  -- 360 cl3    add  chi[x]
        x"4CE8",  -- 361        mul  cks[x]
        x"0206",  -- 362        ld   <ql
        x"8CDC",  -- 363 cl4    st   cl[x]
        x"00C2",  -- 364        ld   xv
        x"309D",  -- 365        sub  one
        x"E15D",  -- 366        jp   cl1
        x"810B",  -- 367        st   rs
        x"00C5",  -- 368        ld   s8
        x"8117",  -- 369        st   de
        x"012F",  -- 370        ld   c608
        x"C27F",  -- 371        jmp  div
        x"80C3",  -- 372 di1    st   t
        x"00AE",  -- 373        ld   w1
        x"500C",  -- 374        shr  6
        x"8173",  -- 375        st   wl
        x"00C3",  -- 376        ld   t
        x"3173",  -- 377        sub  wl
        x"D17C",  -- 378        jn   zz1
        x"00A1",  -- 379        ld   zero
        x"1173",  -- 380 zz1    add  wl
        x"8224",  -- 381        st   >z2
        x"00C3",  -- 382        ld   t
        x"410A",  -- 383        mul  zn+2
        x"0206",  -- 384        ld   <ql
        x"10C3",  -- 385        add  t
        x"80C3",  -- 386        st   t
        x"10C3",  -- 387        add  t
        x"3173",  -- 388        sub  wl
        x"D187",  -- 389        jn   zz2
        x"00A1",  -- 390        ld   zero
        x"1173",  -- 391 zz2    add  wl
        x"10C8",  -- 392        add  f3
        x"8228",  -- 393        st   >z3
        x"00A1",  -- 394        ld   zero
        x"80C9",  -- 395        st   rim
        x"0113",  -- 396        ld   s9
        x"D1A2",  -- 397        jn   ri2
        x"00DE",  -- 398        ld   cl+2
        x"309D",  -- 399        sub  one
        x"D1A2",  -- 400        jn   ri2
        x"010F",  -- 401        ld   s28
        x"8117",  -- 402        st   de
        x"00A1",  -- 403        ld   zero
        x"810B",  -- 404        st   rs
        x"01CF",  -- 405        ld   c32
        x"C27F",  -- 406        jmp  div
        x"4137",  -- 407 di2    mul  c128
        x"0206",  -- 408        ld   <ql
        x"80C3",  -- 409        st   t
        x"00C7",  -- 410        ld   w2
        x"618D",  -- 411        mulq c3932
        x"30C3",  -- 412        sub  t
        x"E19F",  -- 413        jp   ri1
        x"00A1",  -- 414        ld   zero
        x"10C3",  -- 415 ri1    add  t
        x"60DE",  -- 416        mulq cl+2
        x"80C9",  -- 417        st   rim
        x"00DC",  -- 418 ri2    ld   cl
        x"60B7",  -- 419        mulq c24575
        x"119D",  -- 420        add  c8192
        x"60C7",  -- 421        mulq w2
        x"500E",  -- 422        shr  7
        x"80CA",  -- 423        st   w2b
        x"415F",  -- 424        mul  c256
        x"0206",  -- 425        ld   <ql
        x"10CA",  -- 426        add  w2b
        x"80C3",  -- 427        st   t
        x"00C9",  -- 428        ld   rim
        x"500E",  -- 429        shr  7
        x"80D0",  -- 430        st   u
        x"00C3",  -- 431        ld   t
        x"30D0",  -- 432        sub  u
        x"8250",  -- 433        st   >c
        x"00C9",  -- 434        ld   rim
        x"5012",  -- 435        shr  9
        x"80D0",  -- 436        st   u
        x"00C5",  -- 437        ld   s8                  ; how fast the second comes out: 4/46 of a tile's pixels, in the upper byte
        x"61BF",  -- 438        mulq c356
        x"415F",  -- 439        mul  c256
        x"0206",  -- 440        ld   <ql
        x"10CA",  -- 441        add  w2b
        x"30D0",  -- 442        sub  u
        x"8221",  -- 443        st   >d
        x"00C7",  -- 444        ld   w2
        x"5002",  -- 445        shr  1
        x"80C3",  -- 446        st   t
        x"00C9",  -- 447        ld   rim
        x"5004",  -- 448        shr  2
        x"10C9",  -- 449        add  rim
        x"30C3",  -- 450        sub  t
        x"D1C5",  -- 451        jn   th1
        x"00A1",  -- 452        ld   zero
        x"10C3",  -- 453 th1    add  t
        x"80C3",  -- 454        st   t
        x"00C7",  -- 455        ld   w2
        x"30C3",  -- 456        sub  t
        x"8117",  -- 457        st   de
        x"009D",  -- 458        ld   one
        x"810B",  -- 459        st   rs
        x"0116",  -- 460        ld   n3
        x"C27F",  -- 461        jmp  div
        x"80D0",  -- 462 di3    st   u
        x"00DD",  -- 463        ld   cl+1                ; .66 x (.38 .. 1), or none
        x"309D",  -- 464        sub  one
        x"D1D8",  -- 465        jn   th2
        x"6146",  -- 466        mulq c13409
        x"119F",  -- 467        add  c8218
        x"500E",  -- 468        shr  7
        x"415F",  -- 469        mul  c256
        x"0206",  -- 470        ld   <ql
        x"C1D9",  -- 471        jmp  th3
        x"00A1",  -- 472 th2    ld   zero
        x"10D0",  -- 473 th3    add  u
        x"8222",  -- 474        st   >e
        x"0108",  -- 475        ld   zn
        x"8310",  -- 476        st   >x
        x"020A",  -- 477        ld   <sw
        x"D1E1",  -- 478        jn   rn1
        x"01AF",  -- 479        ld   c33
        x"C1E2",  -- 480        jmp  rn2
        x"013F",  -- 481 rn1    ld   c175
        x"4209",  -- 482 rn2    mul  <ft
        x"0206",  -- 483        ld   <ql
        x"10CD",  -- 484        add  run
        x"80CD",  -- 485        st   run
        x"1D90",  -- 486        add  rn0[x]
        x"8242",  -- 487        st   >rn
        x"0127",  -- 488        ld   c61
        x"4209",  -- 489        mul  <ft
        x"0206",  -- 490        ld   <ql
        x"10CE",  -- 491        add  swt
        x"80CE",  -- 492        st   swt
        x"8241",  -- 493        st   >sy
        x"8304",  -- 494        st   >go                 ; the view's numbers are all there: the field's start is added up
        x"00DC",  -- 495        ld   cl
        x"60DC",  -- 496        mulq cl
        x"80C3",  -- 497        st   t
        x"618F",  -- 498        mulq c5120
        x"80D0",  -- 499        st   u
        x"00DD",  -- 500        ld   cl+1
        x"60DD",  -- 501        mulq cl+1
        x"80C4",  -- 502        st   g
        x"0113",  -- 503        ld   s9
        x"E1FC",  -- 504        jp   ta1
        x"00A1",  -- 505        ld   zero
        x"80C3",  -- 506        st   t
        x"80C4",  -- 507        st   g
        x"00C3",  -- 508 ta1    ld   t
        x"60B9",  -- 509        mulq c29184
        x"81B7",  -- 510        st   sv+7
        x"10D0",  -- 511        add  u
        x"81B8",  -- 512        st   sv+8
        x"00DD",  -- 513        ld   cl+1
        x"60DD",  -- 514        mulq cl+1
        x"619E",  -- 515        mulq c10752
        x"80D0",  -- 516        st   u
        x"00C4",  -- 517        ld   g
        x"60B8",  -- 518        mulq c25856
        x"81BB",  -- 519        st   sv+11
        x"10D0",  -- 520        add  u
        x"81BC",  -- 521        st   sv+12
        x"00FB",  -- 522        ld   e+3
        x"60A5",  -- 523        mulq c5
        x"10A5",  -- 524        add  c5
        x"81CB",  -- 525        st   sd+11
        x"81CC",  -- 526        st   sd+12
        x"81DB",  -- 527        st   se+11
        x"81DC",  -- 528        st   se+12
        x"00DD",  -- 529        ld   cl+1
        x"60AB",  -- 530        mulq c18
        x"80C3",  -- 531        st   t
        x"00AF",  -- 532        ld   c28
        x"30C3",  -- 533        sub  t
        x"81CD",  -- 534        st   sd+13
        x"81DD",  -- 535        st   se+13
        x"0208",  -- 536        ld   <cls
        x"8310",  -- 537        st   >x
        x"0D38",  -- 538        ld   nu[x]
        x"810E",  -- 539 un1    st   nn
        x"00CF",  -- 540        ld   un
        x"309D",  -- 541        sub  one
        x"E220",  -- 542        jp   un2
        x"00B0",  -- 543        ld   c35
        x"80CF",  -- 544 un2    st   un
        x"8310",  -- 545        st   >x
        x"30A8",  -- 546        sub  c15
        x"E24E",  -- 547        jp   pa0
        x"0DA0",  -- 548        ld   sa[x]
        x"8308",  -- 549        st   >ka
        x"5012",  -- 550        shr  9
        x"80C4",  -- 551        st   g
        x"0DB0",  -- 552        ld   sv[x]
        x"80D0",  -- 553        st   u
        x"0DC0",  -- 554        ld   sd[x]
        x"80D1",  -- 555        st   u+1
        x"00CF",  -- 556        ld   un
        x"30A6",  -- 557        sub  c7
        x"E242",  -- 558        jp   sh1
        x"00D0",  -- 559 wi1    ld   u
        x"60CC",  -- 560        mulq wb
        x"10CB",  -- 561        add  wa
        x"316F",  -- 562        sub  c15073
        x"D235",  -- 563        jn   wi2
        x"00A1",  -- 564        ld   zero
        x"116F",  -- 565 wi2    add  c15073
        x"8281",  -- 566        st   >tw
        x"00D0",  -- 567        ld   u
        x"10D1",  -- 568        add  u+1
        x"80D0",  -- 569        st   u
        x"00D1",  -- 570        ld   u+1
        x"1DD0",  -- 571        add  se[x]
        x"80D1",  -- 572        st   u+1
        x"00C4",  -- 573        ld   g
        x"309D",  -- 574        sub  one
        x"80C4",  -- 575        st   g
        x"E22F",  -- 576        jp   wi1
        x"C27B",  -- 577        jmp  un9
        x"00D0",  -- 578 sh1    ld   u
        x"8282",  -- 579        st   >tx
        x"10D1",  -- 580        add  u+1
        x"80D0",  -- 581        st   u
        x"00D1",  -- 582        ld   u+1
        x"1DD0",  -- 583        add  se[x]
        x"80D1",  -- 584        st   u+1
        x"00C4",  -- 585        ld   g
        x"309D",  -- 586        sub  one
        x"80C4",  -- 587        st   g
        x"E242",  -- 588        jp   sh1
        x"C27B",  -- 589        jmp  un9
        x"80C3",  -- 590 pa0    st   t
        x"40AD",  -- 591        mul  c9363               ; (a seventh)
        x"10C3",  -- 592        add  t
        x"41CF",  -- 593        mul  c32
        x"0206",  -- 594        ld   <ql
        x"8308",  -- 595        st   >ka
        x"010C",  -- 596        ld   zn+4
        x"40AC",  -- 597        mul  c21
        x"0206",  -- 598        ld   <ql
        x"10C3",  -- 599        add  t
        x"1137",  -- 600        add  c128
        x"8310",  -- 601        st   >x
        x"020B",  -- 602        ld   <tb
        x"415F",  -- 603        mul  c256
        x"0206",  -- 604        ld   <ql
        x"5010",  -- 605        shr  8
        x"80D1",  -- 606        st   u+1
        x"020B",  -- 607        ld   <tb
        x"5010",  -- 608        shr  8
        x"40A9",  -- 609        mul  c16
        x"0206",  -- 610        ld   <ql
        x"10A7",  -- 611        add  c8
        x"30D1",  -- 612        sub  u+1
        x"80D0",  -- 613        st   u
        x"01DF",  -- 614        ld   c31
        x"80C4",  -- 615        st   g
        x"00D0",  -- 616 pa4    ld   u
        x"10D1",  -- 617        add  u+1
        x"80D0",  -- 618        st   u
        x"5008",  -- 619        shr  4
        x"D270",  -- 620        jn   pa5
        x"8310",  -- 621        st   >x
        x"020B",  -- 622        ld   <tb
        x"C276",  -- 623        jmp  pa6
        x"80C3",  -- 624 pa5    st   t
        x"009E",  -- 625        ld   mone
        x"30C3",  -- 626        sub  t
        x"8310",  -- 627        st   >x
        x"020B",  -- 628        ld   <tb
        x"115F",  -- 629        add  c256
        x"8284",  -- 630 pa6    st   >tp
        x"00C4",  -- 631        ld   g
        x"309D",  -- 632        sub  one
        x"80C4",  -- 633        st   g
        x"E268",  -- 634        jp   pa4
        x"010E",  -- 635 un9    ld   nn
        x"309D",  -- 636        sub  one
        x"E21B",  -- 637        jp   un1
        x"C27E",  -- 638 halt   jmp  halt
        x"80D0",  -- 639 div    st   u
        x"009D",  -- 640        ld   one
        x"8109",  -- 641        st   r
        x"00D0",  -- 642 dv1    ld   u
        x"10D0",  -- 643        add  u
        x"3117",  -- 644        sub  de
        x"D28B",  -- 645        jn   dv2
        x"80D0",  -- 646        st   u
        x"0109",  -- 647        ld   r
        x"1109",  -- 648        add  r
        x"109D",  -- 649        add  one
        x"C28F",  -- 650        jmp  dv3
        x"1117",  -- 651 dv2    add  de
        x"80D0",  -- 652        st   u
        x"0109",  -- 653        ld   r
        x"1109",  -- 654        add  r
        x"8109",  -- 655 dv3    st   r
        x"315F",  -- 656        sub  c256
        x"D282",  -- 657        jn   dv1
        x"80C3",  -- 658        st   t
        x"010B",  -- 659        ld   rs
        x"D299",  -- 660        jn   dva
        x"309D",  -- 661        sub  one
        x"D29B",  -- 662        jn   dvb
        x"00C3",  -- 663        ld   t
        x"C1CE",  -- 664        jmp  di3
        x"00C3",  -- 665 dva    ld   t
        x"C174",  -- 666        jmp  di1
        x"00C3",  -- 667 dvb    ld   t
        x"C197",  -- 668        jmp  di2
        x"0001",  -- 669 one    1
        x"FFFF",  -- 670 mone   -1
        x"8000",  -- 671 cmin   -32768
        x"7FFF",  -- 672 c7fff  32767
        x"0000",  -- 673 zero   0
        x"0002",  -- 674 c2     2
        x"FFFE",  -- 675 cm2    -2
        x"0004",  -- 676 c4     4
        x"0005",  -- 677 c5     5
        x"0007",  -- 678 c7     7
        x"0008",  -- 679 c8     8
        x"000F",  -- 680 c15    15
        x"0010",  -- 681 c16    16
        x"0011",  -- 682 c17    17
        x"0012",  -- 683 c18    18
        x"0015",  -- 684 c21    21
        x"2493",  -- 685 c9363  9363
        x"0000",  -- 686 w1     0
        x"001C",  -- 687 c28    28
        x"0023",  -- 688 c35    35
        x"4000",  -- 689 c16384 16384
        x"4003",  -- 690 c16387 16387
        x"44CD",  -- 691 c17613 17613
        x"4EC5",  -- 692 c20165 20165
        x"5A82",  -- 693 c23170 23170
        x"5EB8",  -- 694 c24248 24248
        x"5FFF",  -- 695 c24575 24575
        x"6500",  -- 696 c25856 25856
        x"7200",  -- 697 c29184 29184
        x"5883",  -- 698 p1     22659
        x"1D43",  -- 699 p2     7491
        x"04C0",  -- 700 p3     1216
        x"1062",  -- 701 cd0    4194
        x"0AD0",  -- 702 cd1    2768
        x"30A4",  -- 703 cd2    12452
        x"0000",  -- 704 fc     0
        x"0000",  -- 705 bt     0
        x"0000",  -- 706 xv     0
        x"0000",  -- 707 t      0
        x"0000",  -- 708 g      0
        x"0000",  -- 709 s8     0
        x"0000",  -- 710 w      0
        x"0000",  -- 711 w2     0
        x"0000",  -- 712 f3     0
        x"0000",  -- 713 rim    0
        x"0000",  -- 714 w2b    0
        x"0000",  -- 715 wa     0
        x"0000",  -- 716 wb     0
        x"0000",  -- 717 run    0
        x"0000",  -- 718 swt    0
        x"0000",  -- 719 un     0
        x"0000",  -- 720 u      0, 0
        x"0000",  -- 721        0, 0
        x"0000",  -- 722 hs     0, 0
        x"0000",  -- 723        0, 0
        x"0000",  -- 724 ofs    0, 8
        x"0008",  -- 725        0, 8
        x"0000",  -- 726 fu     0, 0
        x"0000",  -- 727        0, 0
        x"0000",  -- 728 fv     0, 0
        x"0000",  -- 729        0, 0
        x"0000",  -- 730 fm     0, 0
        x"0000",  -- 731        0, 0
        x"0000",  -- 732 cl     0, 0, 0, 0
        x"0000",  -- 733        0, 0, 0, 0
        x"0000",  -- 734        0, 0, 0, 0
        x"0000",  -- 735        0, 0, 0, 0
        x"00F0",  -- 736 clo    240, 208, 72, 0
        x"00D0",  -- 737        240, 208, 72, 0
        x"0048",  -- 738        240, 208, 72, 0
        x"0000",  -- 739        240, 208, 72, 0
        x"0170",  -- 740 chi    368, 256, 72, 0
        x"0100",  -- 741        368, 256, 72, 0
        x"0048",  -- 742        368, 256, 72, 0
        x"0000",  -- 743        368, 256, 72, 0
        x"0059",  -- 744 cks    89, 127, 455, 0
        x"007F",  -- 745        89, 127, 455, 0
        x"01C7",  -- 746        89, 127, 455, 0
        x"0000",  -- 747        89, 127, 455, 0
        x"0000",  -- 748
        x"0000",  -- 749
        x"0000",  -- 750
        x"0000",  -- 751
        x"4500",  -- 752 h      17664, 8192, 19648, 22912, 2624, 32736, 0, 8192
        x"2000",  -- 753        17664, 8192, 19648, 22912, 2624, 32736, 0, 8192
        x"4CC0",  -- 754        17664, 8192, 19648, 22912, 2624, 32736, 0, 8192
        x"5980",  -- 755        17664, 8192, 19648, 22912, 2624, 32736, 0, 8192
        x"0A40",  -- 756        17664, 8192, 19648, 22912, 2624, 32736, 0, 8192
        x"7FE0",  -- 757        17664, 8192, 19648, 22912, 2624, 32736, 0, 8192
        x"0000",  -- 758        17664, 8192, 19648, 22912, 2624, 32736, 0, 8192
        x"2000",  -- 759        17664, 8192, 19648, 22912, 2624, 32736, 0, 8192
        x"4500",  -- 760 e      17664, 8192, 19648, 22912, 2624, 32736, 0, 8192
        x"2000",  -- 761        17664, 8192, 19648, 22912, 2624, 32736, 0, 8192
        x"4CC0",  -- 762        17664, 8192, 19648, 22912, 2624, 32736, 0, 8192
        x"5980",  -- 763        17664, 8192, 19648, 22912, 2624, 32736, 0, 8192
        x"0A40",  -- 764        17664, 8192, 19648, 22912, 2624, 32736, 0, 8192
        x"7FE0",  -- 765        17664, 8192, 19648, 22912, 2624, 32736, 0, 8192
        x"0000",  -- 766        17664, 8192, 19648, 22912, 2624, 32736, 0, 8192
        x"2000",  -- 767        17664, 8192, 19648, 22912, 2624, 32736, 0, 8192
        x"000C",  -- 768 nz     12, 0, 4, 0, 6, 0, 0, 0
        x"0000",  -- 769        12, 0, 4, 0, 6, 0, 0, 0
        x"0004",  -- 770        12, 0, 4, 0, 6, 0, 0, 0
        x"0000",  -- 771        12, 0, 4, 0, 6, 0, 0, 0
        x"0006",  -- 772        12, 0, 4, 0, 6, 0, 0, 0
        x"0000",  -- 773        12, 0, 4, 0, 6, 0, 0, 0
        x"0000",  -- 774        12, 0, 4, 0, 6, 0, 0, 0
        x"0000",  -- 775        12, 0, 4, 0, 6, 0, 0, 0
        x"0000",  -- 776 zn     0
        x"0000",  -- 777 r      0
        x"0000",  -- 778        0
        x"0000",  -- 779 rs     0
        x"0000",  -- 780        0
        x"0000",  -- 781 kk     0
        x"0000",  -- 782 nn     0
        x"0000",  -- 783 s28    0
        x"0000",  -- 784 g0     0
        x"0000",  -- 785 s7     0
        x"0000",  -- 786        0
        x"0000",  -- 787 s9     0
        x"0000",  -- 788        0
        x"0000",  -- 789 lm     0
        x"0000",  -- 790 n3     0
        x"0001",  -- 791 de     1
        x"4BCE",  -- 792 is     19406, 9703, 6469, 4852, 23170, 11585, 7723, 5793
        x"25E7",  -- 793        19406, 9703, 6469, 4852, 23170, 11585, 7723, 5793
        x"1945",  -- 794        19406, 9703, 6469, 4852, 23170, 11585, 7723, 5793
        x"12F4",  -- 795        19406, 9703, 6469, 4852, 23170, 11585, 7723, 5793
        x"5A82",  -- 796        19406, 9703, 6469, 4852, 23170, 11585, 7723, 5793
        x"2D41",  -- 797        19406, 9703, 6469, 4852, 23170, 11585, 7723, 5793
        x"1E2B",  -- 798        19406, 9703, 6469, 4852, 23170, 11585, 7723, 5793
        x"16A1",  -- 799        19406, 9703, 6469, 4852, 23170, 11585, 7723, 5793
        x"FC40",  -- 800 hw     -960, -960, -640, -360, -360, -360, -360
        x"FC40",  -- 801        -960, -960, -640, -360, -360, -360, -360
        x"FD80",  -- 802        -960, -960, -640, -360, -360, -360, -360
        x"FE98",  -- 803        -960, -960, -640, -360, -360, -360, -360
        x"FE98",  -- 804        -960, -960, -640, -360, -360, -360, -360
        x"FE98",  -- 805        -960, -960, -640, -360, -360, -360, -360
        x"FE98",  -- 806        -960, -960, -640, -360, -360, -360, -360
        x"003D",  -- 807 c61    61
        x"FBC8",  -- 808 hn     -1080, -540, -720, -480, -240, -576, -288
        x"FDE4",  -- 809        -1080, -540, -720, -480, -240, -576, -288
        x"FD30",  -- 810        -1080, -540, -720, -480, -240, -576, -288
        x"FE20",  -- 811        -1080, -540, -720, -480, -240, -576, -288
        x"FF10",  -- 812        -1080, -540, -720, -480, -240, -576, -288
        x"FDC0",  -- 813        -1080, -540, -720, -480, -240, -576, -288
        x"FEE0",  -- 814        -1080, -540, -720, -480, -240, -576, -288
        x"0260",  -- 815 c608   608
        x"0438",  -- 816 hp     1080, 540, 720, 480, 240, 576, 288
        x"021C",  -- 817        1080, 540, 720, 480, 240, 576, 288
        x"02D0",  -- 818        1080, 540, 720, 480, 240, 576, 288
        x"01E0",  -- 819        1080, 540, 720, 480, 240, 576, 288
        x"00F0",  -- 820        1080, 540, 720, 480, 240, 576, 288
        x"0240",  -- 821        1080, 540, 720, 480, 240, 576, 288
        x"0120",  -- 822        1080, 540, 720, 480, 240, 576, 288
        x"0080",  -- 823 c128   128
        x"0013",  -- 824 nu     19, 7, 8, 5, 1, 5, 1
        x"0007",  -- 825        19, 7, 8, 5, 1, 5, 1
        x"0008",  -- 826        19, 7, 8, 5, 1, 5, 1
        x"0005",  -- 827        19, 7, 8, 5, 1, 5, 1
        x"0001",  -- 828        19, 7, 8, 5, 1, 5, 1
        x"0005",  -- 829        19, 7, 8, 5, 1, 5, 1
        x"0001",  -- 830        19, 7, 8, 5, 1, 5, 1
        x"00AF",  -- 831 c175   175
        x"7FFF",  -- 832 pw     32767, 16384, 8192, 4096, 2048
        x"4000",  -- 833        32767, 16384, 8192, 4096, 2048
        x"2000",  -- 834        32767, 16384, 8192, 4096, 2048
        x"1000",  -- 835        32767, 16384, 8192, 4096, 2048
        x"0800",  -- 836        32767, 16384, 8192, 4096, 2048
        x"2C29",  -- 837 c11305 11305
        x"3461",  -- 838 c13409 13409
        x"35C3",  -- 839 c13763 13763
        x"0000",  -- 840
        x"0000",  -- 841
        x"0000",  -- 842
        x"0000",  -- 843
        x"0000",  -- 844
        x"0000",  -- 845
        x"0000",  -- 846
        x"0000",  -- 847
        x"0001",  -- 848 mi     1, 1, 1, 2, 2, 2, 2
        x"0001",  -- 849        1, 1, 1, 2, 2, 2, 2
        x"0001",  -- 850        1, 1, 1, 2, 2, 2, 2
        x"0002",  -- 851        1, 1, 1, 2, 2, 2, 2
        x"0002",  -- 852        1, 1, 1, 2, 2, 2, 2
        x"0002",  -- 853        1, 1, 1, 2, 2, 2, 2
        x"0002",  -- 854        1, 1, 1, 2, 2, 2, 2
        x"03C4",  -- 855 c964   964
        x"0000",  -- 856        0, 1, 0, 1, 2, 0, 1
        x"0001",  -- 857        0, 1, 0, 1, 2, 0, 1
        x"0000",  -- 858        0, 1, 0, 1, 2, 0, 1
        x"0001",  -- 859        0, 1, 0, 1, 2, 0, 1
        x"0002",  -- 860        0, 1, 0, 1, 2, 0, 1
        x"0000",  -- 861        0, 1, 0, 1, 2, 0, 1
        x"0001",  -- 862        0, 1, 0, 1, 2, 0, 1
        x"0100",  -- 863 c256   256
        x"0000",  -- 864 mf     0, 0, 16384, 0, 0, 0, 0
        x"0000",  -- 865        0, 0, 16384, 0, 0, 0, 0
        x"4000",  -- 866        0, 0, 16384, 0, 0, 0, 0
        x"0000",  -- 867        0, 0, 16384, 0, 0, 0, 0
        x"0000",  -- 868        0, 0, 16384, 0, 0, 0, 0
        x"0000",  -- 869        0, 0, 16384, 0, 0, 0, 0
        x"0000",  -- 870        0, 0, 16384, 0, 0, 0, 0
        x"3852",  -- 871 c14418 14418
        x"4000",  -- 872        16384, 0, 24576, 4096, 8192, 30720, 28672
        x"0000",  -- 873        16384, 0, 24576, 4096, 8192, 30720, 28672
        x"6000",  -- 874        16384, 0, 24576, 4096, 8192, 30720, 28672
        x"1000",  -- 875        16384, 0, 24576, 4096, 8192, 30720, 28672
        x"2000",  -- 876        16384, 0, 24576, 4096, 8192, 30720, 28672
        x"7800",  -- 877        16384, 0, 24576, 4096, 8192, 30720, 28672
        x"7000",  -- 878        16384, 0, 24576, 4096, 8192, 30720, 28672
        x"3AE1",  -- 879 c15073 15073
        x"0000",  -- 880 pp     0
        x"0020",  -- 881 xhi    32
        x"0000",  -- 882        0
        x"0000",  -- 883 wl     0
        x"0000",  -- 884        0, 0, 0, 0
        x"0000",  -- 885        0, 0, 0, 0
        x"0000",  -- 886        0, 0, 0, 0
        x"0000",  -- 887        0, 0, 0, 0
        x"0000",  -- 888 ylo    0
        x"0020",  -- 889 yhi    32
        x"0000",  -- 890        0, 0, 0, 0, 0, 0
        x"0000",  -- 891        0, 0, 0, 0, 0, 0
        x"0000",  -- 892        0, 0, 0, 0, 0, 0
        x"0000",  -- 893        0, 0, 0, 0, 0, 0
        x"0000",  -- 894        0, 0, 0, 0, 0, 0
        x"0000",  -- 895        0, 0, 0, 0, 0, 0
        x"0200",  -- 896 lim    512, 1536, 512, 2560, 512, 1536, 512, 2560, 512, 2560, 1536, 3584
        x"0600",  -- 897        512, 1536, 512, 2560, 512, 1536, 512, 2560, 512, 2560, 1536, 3584
        x"0200",  -- 898        512, 1536, 512, 2560, 512, 1536, 512, 2560, 512, 2560, 1536, 3584
        x"0A00",  -- 899        512, 1536, 512, 2560, 512, 1536, 512, 2560, 512, 2560, 1536, 3584
        x"0200",  -- 900        512, 1536, 512, 2560, 512, 1536, 512, 2560, 512, 2560, 1536, 3584
        x"0600",  -- 901        512, 1536, 512, 2560, 512, 1536, 512, 2560, 512, 2560, 1536, 3584
        x"0200",  -- 902        512, 1536, 512, 2560, 512, 1536, 512, 2560, 512, 2560, 1536, 3584
        x"0A00",  -- 903        512, 1536, 512, 2560, 512, 1536, 512, 2560, 512, 2560, 1536, 3584
        x"0200",  -- 904        512, 1536, 512, 2560, 512, 1536, 512, 2560, 512, 2560, 1536, 3584
        x"0A00",  -- 905        512, 1536, 512, 2560, 512, 1536, 512, 2560, 512, 2560, 1536, 3584
        x"0600",  -- 906        512, 1536, 512, 2560, 512, 1536, 512, 2560, 512, 2560, 1536, 3584
        x"0E00",  -- 907        512, 1536, 512, 2560, 512, 1536, 512, 2560, 512, 2560, 1536, 3584
        x"0A3D",  -- 908 c2621  2621
        x"0F5C",  -- 909 c3932  3932
        x"1000",  -- 910 c4096  4096
        x"1400",  -- 911 c5120  5120
        x"0E00",  -- 912 rn0    3584, 4608, 6144, 3584, 4608, 6144, 3584, 4608, 6144, 3584, 4608, 6144
        x"1200",  -- 913        3584, 4608, 6144, 3584, 4608, 6144, 3584, 4608, 6144, 3584, 4608, 6144
        x"1800",  -- 914        3584, 4608, 6144, 3584, 4608, 6144, 3584, 4608, 6144, 3584, 4608, 6144
        x"0E00",  -- 915        3584, 4608, 6144, 3584, 4608, 6144, 3584, 4608, 6144, 3584, 4608, 6144
        x"1200",  -- 916        3584, 4608, 6144, 3584, 4608, 6144, 3584, 4608, 6144, 3584, 4608, 6144
        x"1800",  -- 917        3584, 4608, 6144, 3584, 4608, 6144, 3584, 4608, 6144, 3584, 4608, 6144
        x"0E00",  -- 918        3584, 4608, 6144, 3584, 4608, 6144, 3584, 4608, 6144, 3584, 4608, 6144
        x"1200",  -- 919        3584, 4608, 6144, 3584, 4608, 6144, 3584, 4608, 6144, 3584, 4608, 6144
        x"1800",  -- 920        3584, 4608, 6144, 3584, 4608, 6144, 3584, 4608, 6144, 3584, 4608, 6144
        x"0E00",  -- 921        3584, 4608, 6144, 3584, 4608, 6144, 3584, 4608, 6144, 3584, 4608, 6144
        x"1200",  -- 922        3584, 4608, 6144, 3584, 4608, 6144, 3584, 4608, 6144, 3584, 4608, 6144
        x"1800",  -- 923        3584, 4608, 6144, 3584, 4608, 6144, 3584, 4608, 6144, 3584, 4608, 6144
        x"170A",  -- 924 c5898  5898
        x"2000",  -- 925 c8192  8192
        x"2A00",  -- 926 c10752 10752
        x"201A",  -- 927 c8218  8218
        x"3400",  -- 928 sa     13312, 20507, 20036, 20588, 20117, 16573, 17118, 32320, 32384, 27840, 4343, 32512, 32576, 32640, 1472
        x"501B",  -- 929        13312, 20507, 20036, 20588, 20117, 16573, 17118, 32320, 32384, 27840, 4343, 32512, 32576, 32640, 1472
        x"4E44",  -- 930        13312, 20507, 20036, 20588, 20117, 16573, 17118, 32320, 32384, 27840, 4343, 32512, 32576, 32640, 1472
        x"506C",  -- 931        13312, 20507, 20036, 20588, 20117, 16573, 17118, 32320, 32384, 27840, 4343, 32512, 32576, 32640, 1472
        x"4E95",  -- 932        13312, 20507, 20036, 20588, 20117, 16573, 17118, 32320, 32384, 27840, 4343, 32512, 32576, 32640, 1472
        x"40BD",  -- 933        13312, 20507, 20036, 20588, 20117, 16573, 17118, 32320, 32384, 27840, 4343, 32512, 32576, 32640, 1472
        x"42DE",  -- 934        13312, 20507, 20036, 20588, 20117, 16573, 17118, 32320, 32384, 27840, 4343, 32512, 32576, 32640, 1472
        x"7E40",  -- 935        13312, 20507, 20036, 20588, 20117, 16573, 17118, 32320, 32384, 27840, 4343, 32512, 32576, 32640, 1472
        x"7E80",  -- 936        13312, 20507, 20036, 20588, 20117, 16573, 17118, 32320, 32384, 27840, 4343, 32512, 32576, 32640, 1472
        x"6CC0",  -- 937        13312, 20507, 20036, 20588, 20117, 16573, 17118, 32320, 32384, 27840, 4343, 32512, 32576, 32640, 1472
        x"10F7",  -- 938        13312, 20507, 20036, 20588, 20117, 16573, 17118, 32320, 32384, 27840, 4343, 32512, 32576, 32640, 1472
        x"7F00",  -- 939        13312, 20507, 20036, 20588, 20117, 16573, 17118, 32320, 32384, 27840, 4343, 32512, 32576, 32640, 1472
        x"7F40",  -- 940        13312, 20507, 20036, 20588, 20117, 16573, 17118, 32320, 32384, 27840, 4343, 32512, 32576, 32640, 1472
        x"7F80",  -- 941        13312, 20507, 20036, 20588, 20117, 16573, 17118, 32320, 32384, 27840, 4343, 32512, 32576, 32640, 1472
        x"05C0",  -- 942        13312, 20507, 20036, 20588, 20117, 16573, 17118, 32320, 32384, 27840, 4343, 32512, 32576, 32640, 1472
        x"0021",  -- 943 c33    33
        x"0000",  -- 944 sv     0, 0, 4182, 16362, 28744, 32724, 32724, 0, 0, 11411, 22735, 0, 0, 0, 0
        x"0000",  -- 945        0, 0, 4182, 16362, 28744, 32724, 32724, 0, 0, 11411, 22735, 0, 0, 0, 0
        x"1056",  -- 946        0, 0, 4182, 16362, 28744, 32724, 32724, 0, 0, 11411, 22735, 0, 0, 0, 0
        x"3FEA",  -- 947        0, 0, 4182, 16362, 28744, 32724, 32724, 0, 0, 11411, 22735, 0, 0, 0, 0
        x"7048",  -- 948        0, 0, 4182, 16362, 28744, 32724, 32724, 0, 0, 11411, 22735, 0, 0, 0, 0
        x"7FD4",  -- 949        0, 0, 4182, 16362, 28744, 32724, 32724, 0, 0, 11411, 22735, 0, 0, 0, 0
        x"7FD4",  -- 950        0, 0, 4182, 16362, 28744, 32724, 32724, 0, 0, 11411, 22735, 0, 0, 0, 0
        x"0000",  -- 951        0, 0, 4182, 16362, 28744, 32724, 32724, 0, 0, 11411, 22735, 0, 0, 0, 0
        x"0000",  -- 952        0, 0, 4182, 16362, 28744, 32724, 32724, 0, 0, 11411, 22735, 0, 0, 0, 0
        x"2C93",  -- 953        0, 0, 4182, 16362, 28744, 32724, 32724, 0, 0, 11411, 22735, 0, 0, 0, 0
        x"58CF",  -- 954        0, 0, 4182, 16362, 28744, 32724, 32724, 0, 0, 11411, 22735, 0, 0, 0, 0
        x"0000",  -- 955        0, 0, 4182, 16362, 28744, 32724, 32724, 0, 0, 11411, 22735, 0, 0, 0, 0
        x"0000",  -- 956        0, 0, 4182, 16362, 28744, 32724, 32724, 0, 0, 11411, 22735, 0, 0, 0, 0
        x"0000",  -- 957        0, 0, 4182, 16362, 28744, 32724, 32724, 0, 0, 11411, 22735, 0, 0, 0, 0
        x"0000",  -- 958        0, 0, 4182, 16362, 28744, 32724, 32724, 0, 0, 11411, 22735, 0, 0, 0, 0
        x"0164",  -- 959 c356   356
        x"0000",  -- 960 sd     0, 2, 207, 402, 197, 0, 0, 3, 3, -713, 552, 7, 7, 10, 1024
        x"0002",  -- 961        0, 2, 207, 402, 197, 0, 0, 3, 3, -713, 552, 7, 7, 10, 1024
        x"00CF",  -- 962        0, 2, 207, 402, 197, 0, 0, 3, 3, -713, 552, 7, 7, 10, 1024
        x"0192",  -- 963        0, 2, 207, 402, 197, 0, 0, 3, 3, -713, 552, 7, 7, 10, 1024
        x"00C5",  -- 964        0, 2, 207, 402, 197, 0, 0, 3, 3, -713, 552, 7, 7, 10, 1024
        x"0000",  -- 965        0, 2, 207, 402, 197, 0, 0, 3, 3, -713, 552, 7, 7, 10, 1024
        x"0000",  -- 966        0, 2, 207, 402, 197, 0, 0, 3, 3, -713, 552, 7, 7, 10, 1024
        x"0003",  -- 967        0, 2, 207, 402, 197, 0, 0, 3, 3, -713, 552, 7, 7, 10, 1024
        x"0003",  -- 968        0, 2, 207, 402, 197, 0, 0, 3, 3, -713, 552, 7, 7, 10, 1024
        x"FD37",  -- 969        0, 2, 207, 402, 197, 0, 0, 3, 3, -713, 552, 7, 7, 10, 1024
        x"0228",  -- 970        0, 2, 207, 402, 197, 0, 0, 3, 3, -713, 552, 7, 7, 10, 1024
        x"0007",  -- 971        0, 2, 207, 402, 197, 0, 0, 3, 3, -713, 552, 7, 7, 10, 1024
        x"0007",  -- 972        0, 2, 207, 402, 197, 0, 0, 3, 3, -713, 552, 7, 7, 10, 1024
        x"000A",  -- 973        0, 2, 207, 402, 197, 0, 0, 3, 3, -713, 552, 7, 7, 10, 1024
        x"0400",  -- 974        0, 2, 207, 402, 197, 0, 0, 3, 3, -713, 552, 7, 7, 10, 1024
        x"0020",  -- 975 c32    32
        x"0000",  -- 976 se     0, 5, 5, -5, -5, 0, 0, 3, 3, 23, 23, 7, 7, 10, 13824
        x"0005",  -- 977        0, 5, 5, -5, -5, 0, 0, 3, 3, 23, 23, 7, 7, 10, 13824
        x"0005",  -- 978        0, 5, 5, -5, -5, 0, 0, 3, 3, 23, 23, 7, 7, 10, 13824
        x"FFFB",  -- 979        0, 5, 5, -5, -5, 0, 0, 3, 3, 23, 23, 7, 7, 10, 13824
        x"FFFB",  -- 980        0, 5, 5, -5, -5, 0, 0, 3, 3, 23, 23, 7, 7, 10, 13824
        x"0000",  -- 981        0, 5, 5, -5, -5, 0, 0, 3, 3, 23, 23, 7, 7, 10, 13824
        x"0000",  -- 982        0, 5, 5, -5, -5, 0, 0, 3, 3, 23, 23, 7, 7, 10, 13824
        x"0003",  -- 983        0, 5, 5, -5, -5, 0, 0, 3, 3, 23, 23, 7, 7, 10, 13824
        x"0003",  -- 984        0, 5, 5, -5, -5, 0, 0, 3, 3, 23, 23, 7, 7, 10, 13824
        x"0017",  -- 985        0, 5, 5, -5, -5, 0, 0, 3, 3, 23, 23, 7, 7, 10, 13824
        x"0017",  -- 986        0, 5, 5, -5, -5, 0, 0, 3, 3, 23, 23, 7, 7, 10, 13824
        x"0007",  -- 987        0, 5, 5, -5, -5, 0, 0, 3, 3, 23, 23, 7, 7, 10, 13824
        x"0007",  -- 988        0, 5, 5, -5, -5, 0, 0, 3, 3, 23, 23, 7, 7, 10, 13824
        x"000A",  -- 989        0, 5, 5, -5, -5, 0, 0, 3, 3, 23, 23, 7, 7, 10, 13824
        x"3600",  -- 990        0, 5, 5, -5, -5, 0, 0, 3, 3, 23, 23, 7, 7, 10, 13824
        x"001F",  -- 991 c31    31
        x"0000",  -- 992 fl     0, 1536, 0, 0, 0, 0, 0, 0, 0, 1536, 0, 0, 0, 0, 0, 0
        x"0600",  -- 993        0, 1536, 0, 0, 0, 0, 0, 0, 0, 1536, 0, 0, 0, 0, 0, 0
        x"0000",  -- 994        0, 1536, 0, 0, 0, 0, 0, 0, 0, 1536, 0, 0, 0, 0, 0, 0
        x"0000",  -- 995        0, 1536, 0, 0, 0, 0, 0, 0, 0, 1536, 0, 0, 0, 0, 0, 0
        x"0000",  -- 996        0, 1536, 0, 0, 0, 0, 0, 0, 0, 1536, 0, 0, 0, 0, 0, 0
        x"0000",  -- 997        0, 1536, 0, 0, 0, 0, 0, 0, 0, 1536, 0, 0, 0, 0, 0, 0
        x"0000",  -- 998        0, 1536, 0, 0, 0, 0, 0, 0, 0, 1536, 0, 0, 0, 0, 0, 0
        x"0000",  -- 999        0, 1536, 0, 0, 0, 0, 0, 0, 0, 1536, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1000        0, 1536, 0, 0, 0, 0, 0, 0, 0, 1536, 0, 0, 0, 0, 0, 0
        x"0600",  -- 1001        0, 1536, 0, 0, 0, 0, 0, 0, 0, 1536, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1002        0, 1536, 0, 0, 0, 0, 0, 0, 0, 1536, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1003        0, 1536, 0, 0, 0, 0, 0, 0, 0, 1536, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1004        0, 1536, 0, 0, 0, 0, 0, 0, 0, 1536, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1005        0, 1536, 0, 0, 0, 0, 0, 0, 0, 1536, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1006        0, 1536, 0, 0, 0, 0, 0, 0, 0, 1536, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1007        0, 1536, 0, 0, 0, 0, 0, 0, 0, 1536, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1008 ll     0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1009        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1010        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1011        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1012        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1013        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1014        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1015        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1016        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1017        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1018        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1019        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1020        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1021        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1022        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000"   -- 1023        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        -- >>>
    );

    signal s_lvq, s_smq, s_pmq : std_logic_vector(15 downto 0) := (others => '0');
    signal s_wq   : unsigned(11 downto 0) := (others => '0');
    signal s_xtq, s_pyq, s_pcq, s_exy, s_exc : std_logic_vector(7 downto 0) := (others => '0');
    signal s_snq, s_kcq, s_rcq, s_tbq : std_logic_vector(15 downto 0) := (others => '0');
    signal s_foxq, s_foyq, s_ruq : std_logic_vector(3 downto 0) := (others => '0');
    signal s_daq, s_dbq, s_d1q, s_d2q, s_deq, s_dmq : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_lv  : signal is true;
    attribute no_rw_check of r_sm  : signal is true;
    attribute no_rw_check of r_pm  : signal is true;
    attribute no_rw_check of r_wd  : signal is true;
    attribute no_rw_check of r_xt  : signal is true;
    attribute no_rw_check of r_py  : signal is true;
    attribute no_rw_check of r_pc  : signal is true;
    attribute no_rw_check of r_da  : signal is true;
    attribute no_rw_check of r_db  : signal is true;
    attribute no_rw_check of r_d1  : signal is true;
    attribute no_rw_check of r_d2  : signal is true;
    attribute no_rw_check of r_de  : signal is true;
    attribute no_rw_check of r_dm  : signal is true;

    -- timing class
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_cls  : std_logic_vector(2 downto 0) := "000";
    signal s_slow : std_logic := '0';                                -- 24 .. 30 fields a second (else 50 / 60)
    signal s_vstep : unsigned(2 downto 0) := "010";                  -- units a pixel, in halves
    signal k_dl   : unsigned(5 downto 0) := to_unsigned(8, 6);       -- 8 x lines of the 1080 in a line
    signal s_wm1  : unsigned(10 downto 0) := to_unsigned(1919, 11);  -- width - 1

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_go   : std_logic;
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt  : unsigned(10 downto 0) := (others => '0');

    -- input
    signal s1_y, s2_y, s3_y, s4_y, s5_y : unsigned(9 downto 0) := (others => '0');
    signal s1_hs, s1_vs, s1_fn, s2_hs, s2_vs, s2_fn : std_logic := '0';
    signal s_av5  : std_logic := '0';
    signal s_le   : std_logic := '0';
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';                                -- field start (no avid for 1024 clocks)
    signal s_x    : unsigned(10 downto 0) := (others => '0');        -- the pixel at t5
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0'); -- S7 .. S11

    -- Osc
    signal o_ph   : unsigned(1 downto 0) := "00";
    signal o_ky   : unsigned(13 downto 0) := (others => '0');
    signal o_vx   : unsigned(12 downto 0) := (others => '0');
    signal o_ra, o_rb, o_rc, o_op : unsigned(11 downto 0) := (others => '0');
    signal o_t    : unsigned(5 downto 0) := (others => '0');
    signal o_n    : std_logic := '0';
    signal o_s    : signed(7 downto 0) := (others => '0');
    signal o_acc  : signed(10 downto 0) := (others => '0');
    signal o_a8   : signed(7 downto 0) := (others => '0');
    signal o_ok   : std_logic := '0';
    signal s4_oy  : unsigned(7 downto 0) := to_unsigned(16, 8);

    -- the smooth camera
    signal m_d    : signed(16 downto 0) := (others => '0');
    signal m_h    : unsigned(15 downto 0) := (others => '0');        -- the mean along the line, 16 a step of width
    signal m_v    : std_logic_vector(10 downto 6) := (others => '0');
    signal m_c, m_c1, m_c2 : unsigned(2 downto 0) := "000";
    signal m_x    : unsigned(7 downto 0) := (others => '0');
    signal m_ra   : unsigned(7 downto 0) := (others => '0');
    signal m_q, m_a0, m_a1 : unsigned(15 downto 0) := (others => '0');
    signal m_sl   : signed(16 downto 0) := (others => '0');
    signal m_i    : unsigned(18 downto 0) := (others => '0');        -- the line above here, 8 x
    signal m_e    : signed(16 downto 0) := (others => '0');
    signal m_b    : unsigned(15 downto 0) := (others => '0');
    signal m_o    : unsigned(15 downto 0) := (others => '0');
    signal m_s    : unsigned(11 downto 0);
    signal m_top  : std_logic := '1';                                -- the first line has nothing above it
    signal m_we   : std_logic := '0';
    signal m_wa   : unsigned(7 downto 0) := (others => '0');

    -- syncs and avid on their way out
    signal p_av   : std_logic_vector(C_LAT - 1 downto C_E - 3) := (others => '0');
    signal p_hs, p_vs : std_logic_vector(C_LAT - 1 downto C_E - 6) := (others => '1');

    -- the processor
    signal c_on   : std_logic := '0';
    signal c_ph   : unsigned(1 downto 0) := "00";
    signal c_pc   : unsigned(C_PMA - 1 downto 0) := (others => '0');
    signal c_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal c_ad, c_ra : unsigned(C_PMA - 1 downto 0);
    signal c_xr   : std_logic_vector(7 downto 0) := (others => '0');
    signal c_in, c_m : std_logic_vector(15 downto 0) := (others => '0');
    signal c_a    : signed(16 downto 0) := (others => '0');
    signal c_qq   : unsigned(15 downto 0) := (others => '0');
    signal c_cnt  : unsigned(5 downto 0) := (others => '0');
    signal c_we, c_ow, c_ex, c_mu : std_logic := '0';
    signal c_ng, c_gr : std_logic;
    signal c_hold : std_logic := '0';                                -- the engine wants the processor's memory: '1' until l_rd is seen ..
    signal l_rd   : std_logic;                                       -- .. '1' in every clock whose address l_adr is taken; the word is in s_pmq a clock later
    signal l_adr  : unsigned(C_PMA - 1 downto 0) := (others => '1');
    signal w_x, w_fc, w_dx, w_go, w_ka, w_tw, w_tx, w_tp, w_sy, w_rn, w_a, w_b, w_c, w_d, w_e, w_z2, w_z3 : std_logic;
    signal s_fc   : unsigned(12 downto 0) := (others => '0');        -- time, 1/60 s
    signal k_wa   : unsigned(9 downto 0) := (others => '0');         -- where the next word of a table goes
    signal q_dx   : unsigned(15 downto 0) := (others => '0');        -- a pixel's step on the page
    signal q_sy   : unsigned(12 downto 0) := (others => '0');        -- the cloth's time
    signal q_rn   : unsigned(9 downto 0) := (others => '0');         -- the colours' time
    signal q_des  : unsigned(3 downto 0) := x"6";                    -- design 0 .. 11
    signal q_th   : unsigned(4 downto 0) := "00100";                 -- how many crossings are cut, of 16
    signal q_th2  : unsigned(2 downto 0) := "001";                   -- the same in the second knot, of 8
    signal q_fm   : unsigned(3 downto 0) := x"4";                    -- the second knot's length in a tile
    signal q_f3   : unsigned(2 downto 0) := "010";                   -- the third's in a tile of the second
    signal q_wl   : unsigned(5 downto 0) := (others => '0');         -- the widest ribbon, in 64ths
    signal q_z2, q_z3 : unsigned(7 downto 0) := (others => '0');     -- below this width the second, the third knot comes out less, 256ths
    signal q_n2   : unsigned(1 downto 0) := "10";                    -- the second knot's strands / 2 - 1
    signal q_w2, q_t2r, q_t2o, q_w3, q_cn : unsigned(7 downto 0) := (others => '0');   -- widths, rims, scale of the third
    signal q_f2, q_f3x : unsigned(7 downto 0) := (others => '0');    -- how fast they come out, by the zoom: 64ths and 32nds a step of the width
    signal q_n2v  : unsigned(2 downto 0);                            -- 1 .. 4
    signal q_n3   : unsigned(1 downto 0);                            -- 1 or 2
    signal q_ds3  : unsigned(2 downto 0);                            -- 3 x design
    signal q_d3   : unsigned(1 downto 0);                            -- design mod 3

    -- output
    signal s_ey   : unsigned(9 downto 0) := (others => '0');         -- light, 0 .. 1023
    signal s_eu, s_ev : signed(9 downto 0) := (others => '0');       -- colour, Cb and Cr
    signal s_oy0, s_oy1, s_oy2, s_oyf : unsigned(9 downto 0) := (others => '0');
    signal s_ou0, s_ou1, s_ou2, s_ouf : signed(9 downto 0) := (others => '0');
    signal s_ov0, s_ov1, s_ov2, s_ovf : signed(9 downto 0) := (others => '0');
    signal s_out  : t_video_stream_yuv444_30b;

    -- the place on the page
    signal a_st   : std_logic_vector(5 downto 0) := (others => '0');       -- a_st(5) = the line's first pixel is next
    signal a_run, a_end, a_clr : std_logic := '0';
    signal a_n    : unsigned(10 downto 0) := (others => '0');
    signal l_ln, l_dv, l_ax, a_ex, a_ey, a_w, a_h : std_logic := '0';
    signal l_k    : unsigned(3 downto 0) := (others => '0');
    signal a_ys   : std_logic_vector(1 downto 0) := "00";
    signal x_op, y_op, xa, ya : unsigned(27 downto 0) := (others => '0');
    -- the cloth
    signal c_par, h1_s, h2_s, h3_s : std_logic := '0';
    signal h1_a   : unsigned(12 downto 0) := (others => '0');
    signal h2_f   : unsigned(4 downto 0) := (others => '0');
    signal h3_p   : signed(9 downto 0) := (others => '0');
    signal h3_v   : signed(10 downto 0) := (others => '0');
    signal e_sx, e_sy : signed(11 downto 0) := (others => '0');
    -- the tile
    signal s_gx, s_gy : unsigned(18 downto 0);
    signal f1x, f1y, f2x, f2y, f3x, f3y, d4x, d4y : unsigned(11 downto 0) := (others => '0');
    signal n1_p, n2_p, n3_p, n4_hv : std_logic := '0';
    signal n2_bt, n2_mx, n2_my, n3_bt, n3_mx, n3_my, n4_mx, n4_my, n4_cx, n4_cy, n3_arc, n4_arc, n4_top, n4_hs : std_logic := '0';
    signal n2_es, n3_es, n4_es, n5_es : unsigned(3 downto 0) := (others => '0');
    signal n3_s   : unsigned(12 downto 0) := (others => '0');
    signal n4_sel, n4_tb : unsigned(9 downto 0) := (others => '0');
    signal n4_v, n5_v : std_logic_vector(5 downto 0) := (others => '0');
    signal n5_b, n5_g, n5_arc, n5_hs, n5_un, n5_bk : std_logic := '0';
    -- one over the width
    signal k1_f   : unsigned(3 downto 0) := (others => '0');
    signal k2_v, k3_v : unsigned(10 downto 0) := (others => '0');
    signal k2_p   : unsigned(4 downto 0) := (others => '0');
    signal k_sm   : std_logic_vector(2 downto 0) := "000";
    signal k_m    : unsigned(11 downto 0);
    -- distance and angle
    type t_cx is array (0 to 6)  of unsigned(12 downto 0);
    type t_cy is array (0 to 11) of unsigned(13 downto 0);
    type t_ca is array (0 to 11) of unsigned(12 downto 0);
    signal cd_x    : t_cx := (others => (others => '0'));
    signal cd_y    : t_cy := (others => (others => '0'));
    signal cd_a    : t_ca := (others => (others => '0'));
    type t_cl is array (7 to 10) of unsigned(12 downto 0);
    signal cd_l    : t_cl := (others => (others => '0'));
    signal cd_t    : std_logic_vector(11 downto 0) := (others => '0');      -- a crossing
    -- across the ribbon
    signal da23   : std_logic_vector(11 downto 0) := (others => '0');
    signal kz24   : unsigned(7 downto 0) := (others => '0');
    signal kz25   : unsigned(3 downto 0) := (others => '0');
    signal rb25, rb26, rl27 : unsigned(8 downto 0) := (others => '0');       -- the rim's width, 512 = the ribbon's half
    signal ks27   : std_logic_vector(1 downto 0) := "00";
    signal sm24, sm25 : std_logic := '0';
    signal u22    : unsigned(13 downto 0) := (others => '0');
    signal v22    : unsigned(8 downto 0) := (others => '0');
    signal u23, u24, u25 : signed(13 downto 0) := (others => '0');
    signal w24, w25 : signed(14 downto 0) := (others => '0');
    signal p26    : signed(16 downto 0) := (others => '0');
    signal kc24   : unsigned(6 downto 0) := (others => '0');
    signal kc25   : unsigned(2 downto 0) := (others => '0');
    signal on27   : std_logic := '0';
    signal x27    : std_logic_vector(8 downto 0) := (others => '0');
    signal s27    : unsigned(11 downto 0) := (others => '0');
    signal cl28, cl29 : std_logic_vector(2 downto 0) := (others => '0');
    signal x28, x29 : std_logic_vector(5 downto 0) := (others => '0');
    signal lu27, lu28, lu29 : unsigned(5 downto 0) := (others => '0');
    signal bk27, bk28, bk29, b27, g27, ar27 : std_logic := '0';
    signal es27   : unsigned(3 downto 0) := (others => '0');
    -- its colour
    signal e28    : unsigned(11 downto 0) := (others => '0');
    signal q28    : unsigned(7 downto 0) := (others => '0');
    signal pa29, qr29, ph30 : unsigned(9 downto 0) := (others => '0');
    -- the second knot
    signal ld28, e30, t3_31, w2_l, t2r_l, t2o_l, ld42, e44, w3_l : unsigned(7 downto 0) := (others => '0');   -- narrower than it takes for all of it
    signal ld29, ld43 : unsigned(3 downto 0) := (others => '0');
    signal e29    : unsigned(9 downto 0) := (others => '0');
    signal e43    : unsigned(8 downto 0) := (others => '0');
    signal w2_31  : unsigned(8 downto 0) := (others => '0');
    signal y27    : signed(13 downto 0) := (others => '0');
    signal ac28   : signed(15 downto 0) := (others => '0');
    signal al28   : unsigned(15 downto 0) := (others => '0');
    signal zx29, zy29 : signed(16 downto 0) := (others => '0');
    signal ci30, ci31, ci32, ci33, ci34, ci35 : unsigned(3 downto 0) := (others => '0');
    signal ai30   : unsigned(4 downto 0) := (others => '0');
    signal z30x, z30y, z31x, z31y, z32x, z32y, d33x, d33y : unsigned(10 downto 0) := (others => '0');
    signal af31, af32, af33, af34, af35 : unsigned(3 downto 0) := (others => '0');
    signal gt_p, eq_p : std_logic_vector(35 downto 31) := (others => '0');
    signal ed31, bx31, h31, a32, bt32, h32, a33, h33, cx33, cy33, cx34, cy34, a34, hh34, lt34 : std_logic := '0';
    signal v31    : unsigned(2 downto 0) := (others => '0');
    signal s32    : unsigned(11 downto 0) := (others => '0');
    signal g33, g43 : unsigned(8 downto 2) := (others => '0');               -- how far outside the strand on top
    signal sc34, sc35, sc36, sc37 : unsigned(3 downto 0) := (others => '0');
    signal m33, m34, op34, ua34, op35, op36, op37, rc35 : unsigned(10 downto 0) := (others => '0');
    signal u35, u36, u37 : signed(10 downto 0) := (others => '0');
    signal sd35, fa35, sd36 : std_logic := '0';
    signal aa36   : unsigned(3 downto 0) := (others => '0');
    signal cc36   : unsigned(2 downto 0) := (others => '0');
    signal la36, la37 : std_logic_vector(1 downto 0) := (others => '0');
    signal x36, x37 : unsigned(4 downto 0) := (others => '0');
    signal st37   : unsigned(4 downto 0) := (others => '0');
    -- the third
    signal t36, t37 : unsigned(11 downto 0) := (others => '0');
    signal rc36   : unsigned(6 downto 0) := (others => '0');
    signal rc37   : unsigned(2 downto 0) := (others => '0');
    signal s38    : unsigned(10 downto 0) := (others => '0');
    signal c37    : signed(11 downto 0) := (others => '0');
    signal c38, c39 : signed(13 downto 0) := (others => '0');
    signal al39   : unsigned(12 downto 0) := (others => '0');
    signal y40x, y40y : unsigned(13 downto 0) := (others => '0');
    signal in_p   : std_logic_vector(46 downto 40) := (others => '0');
    signal cj41   : unsigned(2 downto 0) := (others => '0');
    signal aj41   : unsigned(3 downto 0) := (others => '0');
    signal y41x, y41y, y42x, y42y, d43x, d43y, m44, ua44 : unsigned(8 downto 0) := (others => '0');
    signal ed42, h42, ge42, ed43, h43, ed44, sd44, sd45, sd46, on46 : std_logic := '0';
    signal sk44, sk45, sk46 : unsigned(3 downto 0) := (others => '0');
    signal x45    : unsigned(7 downto 0) := (others => '0');
    signal x46    : unsigned(5 downto 0) := (others => '0');
    -- what is seen
    signal j_2, j_3 : std_logic;
    signal j_xa   : std_logic_vector(8 downto 0);
    signal ps47   : unsigned(4 downto 0) := (others => '0');
    signal lb47, lc42 : unsigned(4 downto 0) := (others => '0');
    signal ll47   : unsigned(6 downto 0) := (others => '0');
    signal lg47   : unsigned(7 downto 0) := (others => '0');
    signal lb48   : unsigned(7 downto 0) := (others => '0');
    signal bk47, bk48, bk49, bk50 : std_logic := '0';
    signal kd47, kd48 : std_logic_vector(1 downto 0) := "00";              -- 01 rim, 10 ground, else a colour by its phase
    signal la48   : unsigned(7 downto 0) := (others => '0');
    signal t48    : unsigned(11 downto 0) := (others => '0');
    signal l49    : unsigned(8 downto 0) := (others => '0');
    signal ya50, ca50 : unsigned(9 downto 0) := (others => '0');
    signal sg50, sg51 : std_logic := '0';
    signal uv_p   : std_logic_vector(51 downto 48) := (others => '0');
    signal j_pa   : unsigned(7 downto 0);
    signal j_ya, j_ca : unsigned(8 downto 0);
begin
    ---------------------------------------------------------------------------
    -- Timing class (free running)
    ---------------------------------------------------------------------------
    p_tid : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            case to_integer(unsigned(s_tid)) is
                when 0 =>                                                          -- 480i
                    s_cls <= "100"; s_wm1 <= to_unsigned(719, 11);
                    k_dl  <= to_unsigned(36, 6); s_vstep <= "100";
                when 4 =>                                                          -- 480p
                    s_cls <= "011"; s_wm1 <= to_unsigned(719, 11);
                    k_dl  <= to_unsigned(18, 6); s_vstep <= "100";
                when 8 =>                                                          -- 576i
                    s_cls <= "110"; s_wm1 <= to_unsigned(719, 11);
                    k_dl  <= to_unsigned(30, 6); s_vstep <= "100";
                when 12 =>                                                         -- 576p
                    s_cls <= "101"; s_wm1 <= to_unsigned(719, 11);
                    k_dl  <= to_unsigned(15, 6); s_vstep <= "100";
                when 5 | 6 | 14 =>                                                 -- 720p
                    s_cls <= "010"; s_wm1 <= to_unsigned(1279, 11);
                    k_dl  <= to_unsigned(12, 6); s_vstep <= "011";
                when 1 | 2 | 10 =>                                                 -- 1080i
                    s_cls <= "001"; s_wm1 <= to_unsigned(1919, 11);
                    k_dl  <= to_unsigned(16, 6); s_vstep <= "010";
                when others =>                                                     -- 1080p
                    s_cls <= "000"; s_wm1 <= to_unsigned(1919, 11);
                    k_dl  <= to_unsigned(8, 6);  s_vstep <= "010";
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
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            s2_y  <= s1_y;
            s2_hs <= s1_hs; s2_vs <= s1_vs; s2_fn <= s1_fn;
            s3_y  <= s2_y;
            s4_y  <= s3_y;
            if s_sw(4) = '1' then                      -- S11
                s5_y <= s4_oy & "00";
            else
                s5_y <= s4_y;
            end if;
            s_av5 <= g_avid;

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

            if g_avid = '1' and s_av5 = '0' then
                s_x <= (others => '0');
            else
                s_x <= s_x + 1;
            end if;
            s_wp <= s_wp + 1;
            s_le <= s_av5 and not g_avid;              -- one clock after the line's last pixel is at t5
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Osc: three travelling waves on a 4-pixel grid, one square table shared, summed.
    -- The value of the group of four that began 8 pixels ago; before that the value at the line's start.
    ---------------------------------------------------------------------------
    p_osc : process(clk)
        variable v_y, v_x, v_r : unsigned(11 downto 0);
        variable v_q  : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            -- the line's place down the picture, and from it the three phases at the line's start (1024 a period)
            if s_fld = '1' then
                o_ky <= (others => '0');
            elsif s_le = '1' then
                o_ky <= o_ky + k_dl;
            end if;
            v_y  := shift_right(o_ky, 2)(11 downto 0) + shift_right(o_ky, 4)(11 downto 0);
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
                if s_cls(2) = '1' or s_cls(1 downto 0) = "11" then           -- SD shows the 4:3 middle: 240 units on
                    o_vx <= to_unsigned(480, 13);
                end if;
            else
                o_vx <= o_vx + resize(s_vstep, 13);
            end if;
            -- the group in the pipe when the line starts is dropped
            if g_go = '1' then
                o_ok <= '0';
            elsif o_ph = 1 and g_avid = '1' and s_av5 = '1' and s_x(2) = '1' then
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

            if o_ph = 2 then
                o_acc <= to_signed(32, 11);
            else
                o_acc <= o_acc + resize(o_s, 11);
            end if;
            if o_ph = 2 then
                o_a8 <= o_acc(10) & (o_acc(9 downto 3) + o_acc(10 downto 4));        -- 3/16; the sign stays what it is
            end if;
            if o_ok = '1' and o_ph = 3 then
                s4_oy <= unsigned(std_logic_vector'((not o_a8(7)) & std_logic_vector(o_a8(6 downto 0))));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The camera's light becomes the width a ribbon has there (r_wd), and that is made smooth. m_h follows the line with 1/32 (1080) or 1/16 of the difference; the line above, kept at every 8th pixel and read straight
    -- between those points (m_i), follows m_h with 1/16, 1/8 or 1/4: as smooth at every size. The first line of a field takes m_h as it is.
    --   t5 s5_y   t6 s_wq, the width for this light   t7 m_d   t8 m_h, m_i   t9 m_e, m_b   t10 m_o
    ---------------------------------------------------------------------------
    p_rwd : process(clk)
    begin
        if rising_edge(clk) then
            if w_tw = '1' then
                r_wd(to_integer(k_wa(7 downto 0))) <= std_logic_vector(c_a(13 downto 2));
            end if;
            s_wq <= unsigned(r_wd(to_integer(s5_y(9 downto 2))));
        end if;
    end process;

    p_rsm : process(clk)
    begin
        if rising_edge(clk) then
            if m_we = '1' then
                r_sm(to_integer(m_wa)) <= std_logic_vector(m_o);
            end if;
            s_smq <= r_sm(to_integer(m_ra));
        end if;
    end process;

    p_smo : process(clk)
        variable v_s : signed(16 downto 0);
    begin
        if rising_edge(clk) then
            m_c  <= s_x(2 downto 0);
            m_x  <= s_x(10 downto 3);
            m_c1 <= m_c;
            m_c2 <= m_c1;
            m_v  <= m_v(9 downto 6) & s_av5;                                 -- m_v(k) = the pixel at tk is one
            -- t7, t8: along the line; the first pixel is its own past
            m_d <= signed(unsigned'('0' & s_wq & "0000")) - signed(unsigned'('0' & m_h));
            if m_v(6) = '1' and m_v(7) = '0' then
                m_h <= s_wq & "0000";
                m_d <= (others => '0');
            else
                if s_cls(2 downto 1) = "00" then
                    v_s := shift_right(m_d, 5);
                else
                    v_s := shift_right(m_d, 4);
                end if;
                if m_v(6) = '1' then
                    m_h <= m_h + unsigned(v_s(15 downto 0));
                end if;
            end if;
            -- the line above: this cell's word and the next one's, straight between them. After a line the first two are fetched for the next one
            m_q <= unsigned(s_smq);
            if s_nav = 16 then
                m_ra  <= (others => '0');
                m_top <= '0';
            elsif s_nav = 24 then
                m_ra <= to_unsigned(1, 8);
                m_a1 <= m_q;
            elsif m_v(6) = '1' then
                if m_c = 0 then
                    m_a0 <= m_a1;
                    m_a1 <= m_q;
                elsif m_c = 1 then
                    m_ra <= m_x + 2;
                end if;
            end if;
            if s_fld = '1' then
                m_top <= '1';
            end if;
            m_sl <= signed('0' & m_a1) - signed('0' & m_a0);
            if m_c1 = 0 then
                m_i <= m_a0 & "000";
            else
                m_i <= m_i + unsigned(resize(m_sl, 19));
            end if;
            -- t9, t10
            m_e <= signed('0' & m_h) - signed('0' & m_i(18 downto 3));
            m_b <= m_i(18 downto 3);
            if m_top = '1' then
                v_s := m_e;
            else
                case s_cls is
                    when "000"         => v_s := shift_right(m_e, 4);
                    when "100" | "110" => v_s := shift_right(m_e, 2);
                    when others        => v_s := shift_right(m_e, 3);
                end case;
            end if;
            m_o <= m_b + unsigned(v_s(15 downto 0));
            -- a word at every 8th pixel, and one after the last
            m_we <= '0';
            if m_v(6) = '1' and m_v(7) = '0' then
                m_wa <= (others => '1');
            elsif m_c2 = 1 and (m_v(9) = '1' or m_v(10) = '1') then
                m_we <= '1';
                m_wa <= m_wa + 1;
            end if;
        end if;
    end process;
    m_s <= m_o(15 downto 4);

    ---------------------------------------------------------------------------
    -- The ring: written with avid at t5, syncs at t2; avid comes out at t(C_E - 3), syncs at t(C_E - 6).
    -- From there on flip-flops.
    ---------------------------------------------------------------------------
    p_rlv : process(clk)
    begin
        if rising_edge(clk) then
            r_lv(to_integer(s_wp)) <= x"000" & '0' & s_av5 & s2_vs & s2_hs;
            s_lvq <= r_lv(to_integer(s_wp - (C_E - 9)));
        end if;
    end process;

    p_syn : process(clk)
    begin
        if rising_edge(clk) then
            p_hs(C_LAT - 1 downto C_E - 5) <= p_hs(C_LAT - 2 downto C_E - 6);
            p_vs(C_LAT - 1 downto C_E - 5) <= p_vs(C_LAT - 2 downto C_E - 6);
            p_av(C_LAT - 1 downto C_E - 2) <= p_av(C_LAT - 2 downto C_E - 3);
        end if;
    end process;
    p_hs(C_E - 6) <= s_lvq(0);
    p_vs(C_E - 6) <= s_lvq(1);
    p_av(C_E - 3) <= s_lvq(2);

    ---------------------------------------------------------------------------
    -- Tables and short delays. A delay is written with what is at t<w> and read so that it comes out at t<r>: address = now - (r - w - 1).
    ---------------------------------------------------------------------------
    p_rom : process(clk)
        variable v_a : unsigned(12 downto 0);
    begin
        if rising_edge(clk) then
            s_snq  <= C_SN(to_integer(h1_a(12 downto 5)));
            s_foxq <= C_FO(to_integer(unsigned(std_logic_vector'(q_des(3) & std_logic_vector(q_des(1 downto 0)) & std_logic_vector(s_gx(18 downto 12))))));
            s_foyq <= C_FO(to_integer(unsigned(std_logic_vector'(q_des(3) & std_logic_vector(q_des(1 downto 0)) & std_logic_vector(s_gy(18 downto 12))))));
            s_ruq  <= C_RU(to_integer(unsigned(std_logic_vector'(std_logic_vector(q_des) & s_foxq(3 downto 1) & s_foyq(3 downto 1)))));
            s_kcq  <= C_KC(to_integer(k_m(11 downto 4)));
            s_rcq  <= C_RC(to_integer(m33(10 downto 2) or (10 downto 2 => not a33)));
            s_exy  <= C_XP(to_integer(j_ya));
            s_exc  <= C_XP(to_integer(j_ca));
            s_tbq  <= C_TB(to_integer(unsigned(c_xr)));
        end if;
    end process;

    p_tab : process(clk)
    begin
        if rising_edge(clk) then
            if w_tx = '1' then
                r_xt(to_integer(k_wa(8 downto 0))) <= std_logic_vector(c_a(15 downto 8));
            end if;
            s_xtq <= r_xt(to_integer(unsigned(j_xa)));
        end if;
    end process;

    -- the palette. One output of the processor for both memories: address 0 .. 223 light, 256 .. 479 U, 512 .. 735 V
    p_pal : process(clk)
    begin
        if rising_edge(clk) then
            if w_tp = '1' and k_wa(9 downto 8) = "00" then
                r_py(to_integer(k_wa(7 downto 0))) <= std_logic_vector(c_a(7 downto 0));
            end if;
            s_pyq <= r_py(to_integer(j_pa));
        end if;
    end process;

    p_pac : process(clk)
    begin
        if rising_edge(clk) then
            if w_tp = '1' and k_wa(9 downto 8) /= "00" then
                r_pc(to_integer(k_wa(9) & k_wa(7 downto 0))) <= std_logic_vector(c_a(8 downto 1));
            end if;
            s_pcq <= r_pc(to_integer(uv_p(48) & j_pa));
        end if;
    end process;

    p_dly : process(clk)
        variable v_1 : unsigned(7 downto 0);
        variable v_l : std_logic_vector(5 downto 0);
    begin
        if rising_edge(clk) then
            r_da(to_integer(s_wp)) <= "0000" & k_sm(2) & std_logic_vector(k3_v);                                               -- t16
            s_daq <= r_da(to_integer(s_wp - 5));                                                                               -- t22
            da23  <= s_daq(11 downto 0);
            r_db(to_integer(s_wp)) <= std_logic_vector(n5_es) & n5_v & n5_b & n5_g & n5_arc & n5_hs & n5_un & n5_bk;           -- t15
            s_dbq <= r_db(to_integer(s_wp - 10));                                                                              -- t26
            v_1   := s_wp - 16;
            r_dm(to_integer(s_wp)) <= s_dmq(7 downto 0) & std_logic_vector(m_s(11 downto 4));                                  -- t27, t13
            s_dmq <= r_dm(to_integer(s_wp - 13));                                                                              -- t41, t27
            r_d1(to_integer(s_wp)) <= std_logic_vector(lu29) & std_logic_vector(ph30);                                         -- t29, t30
            s_d1q <= r_d1(to_integer(v_1));                                                                                    -- t46, t47
            v_l   := std_logic_vector(e30(7 downto 2));                                                                        -- (at most 160)
            if e30(7) = '1' and e30(6 downto 5) /= "00" then
                v_l := "101000";
            end if;
            r_d2(to_integer(s_wp)) <= v_l & bk29 & cl29 & x29;                                                                 -- t29 (v_l: t30)
            s_d2q <= r_d2(to_integer(v_1));                                                                                    -- t46
            r_de(to_integer(s_wp)) <= la37 & std_logic_vector(x37) & std_logic_vector(sc37) & std_logic_vector(st37);          -- t37
            s_deq <= r_de(to_integer(s_wp - 8));                                                                               -- t46
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The place on the page. After every line the sixteen words of a list are added to where the line ended (the way back, the way down), and
    -- at the start of a field, from nothing, the sixteen of another (the middle, half a picture back). A line is always s_wm1 + 1 steps long.
    ---------------------------------------------------------------------------
    c_hold <= l_dv;
    l_adr  <= "11111" & l_ln & l_k;

    p_view : process(clk)
        variable v_l, v_h : unsigned(15 downto 0);
    begin
        if rising_edge(clk) then
            a_st  <= a_st(4 downto 0) & g_go;
            a_end <= '0';
            if a_st(5) = '1' then
                a_run <= '1';
                a_n   <= (others => '0');
            elsif a_run = '1' then
                a_n <= a_n + 1;
                if a_n = s_wm1 then
                    a_run <= '0';
                    a_end <= '1';
                end if;
            end if;

            a_clr <= w_go;
            if w_go = '1' then
                l_dv <= '1';
                l_ln <= '0';
            elsif a_end = '1' then
                l_dv <= '1';
                l_ln <= '1';
            elsif l_rd = '1' and l_k = 15 then
                l_dv <= '0';
            end if;
            if l_rd = '1' then
                l_k <= l_k + 1;
            end if;
            a_w  <= l_rd;
            a_h  <= l_k(0);
            l_ax <= l_k(3);
            a_ex <= a_w and not l_ax;
            a_ey <= a_w and l_ax;
            if l_rd = '1' then
                a_ys <= '1' & l_k(0);
            else
                a_ys <= '0' & s_sw(0);
            end if;

            -- a word of the list, or the step (upright: a line does not go down)
            v_l := unsigned(s_pmq);
            if a_w = '0' then
                x_op(15 downto 0) <= q_dx;
            elsif a_h = '0' then
                x_op(15 downto 0) <= v_l;
            else
                x_op(15 downto 0) <= (others => '0');
            end if;
            case a_ys is
                when "00"   => y_op(15 downto 0) <= q_dx;
                when "10"   => y_op(15 downto 0) <= v_l;
                when others => y_op(15 downto 0) <= (others => '0');
            end case;
            if a_w = '1' and a_h = '1' then
                x_op(27 downto 16) <= v_l(11 downto 0);
                y_op(27 downto 16) <= v_l(11 downto 0);
            else
                x_op(27 downto 16) <= (others => '0');
                y_op(27 downto 16) <= (others => '0');
            end if;

            if a_clr = '1' then
                xa <= (others => '0');
            elsif a_run = '1' or a_ex = '1' then
                xa <= xa + x_op;
            end if;
            if a_clr = '1' then
                ya <= (others => '0');
            elsif a_run = '1' or a_ey = '1' then
                ya <= ya + y_op;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The cloth: x moves by a wave of y and y by a wave of x; one table, the two in turn
    ---------------------------------------------------------------------------
    p_cloth : process(clk)
        variable v_a : unsigned(12 downto 0);
        variable v_s : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            c_par <= not c_par;
            if c_par = '1' then
                v_a := not xa(23 downto 11);
            else
                v_a := ya(23 downto 11);
            end if;
            h1_a <= v_a + q_sy;
            h1_s <= c_par;
            h2_f <= h1_a(4 downto 0);
            h2_s <= h1_s;
            h3_p <= resize(f_rows(to_signed(0, 6), signed(s_snq(4 downto 0)), h2_f), 11)(10 downto 1);
            h3_v <= signed(s_snq(15 downto 5));
            h3_s <= h2_s;
            v_s  := (h3_v & '0') + resize(shift_right(h3_p, 4), 12);
            if s_sw(1) = '0' then
                e_sx <= (others => '0');
                e_sy <= (others => '0');
            elsif h3_s = '1' then
                e_sy <= v_s;
            else
                e_sx <= v_s;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The tile. t11 place in it, panel   t12 rule   t13 the arcs' dividing line   t14 which corner, which strand is on top   t15 the numbers for p_cor
    ---------------------------------------------------------------------------
    s_gx <= xa(27 downto 9) + unsigned(resize(e_sx, 19));
    s_gy <= ya(27 downto 9) + unsigned(resize(e_sy, 19));

    p_tile : process(clk)
        variable v_h, v_cx, v_cy : std_logic;
        variable v_e, v_d : unsigned(10 downto 0);
        variable v_g  : unsigned(12 downto 0);
        variable v_t  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            f1x  <= s_gx(11 downto 0);
            f1y  <= s_gy(11 downto 0);
            n1_p <= s_gx(12) xor s_gy(12);
            -- t12
            f2x <= f1x; f2y <= f1y; n2_p <= n1_p;
            n2_bt <= f_bt(std_logic_vector(q_des(1 downto 0)), s_foxq(2 downto 1), s_foyq(2 downto 1)) xor s_foxq(0) xor s_foyq(0);
            n2_mx <= s_foxq(0);
            n2_my <= s_foyq(0);
            n2_es <= resize(unsigned(s_foxq(3 downto 1)), 4) + unsigned(s_foyq(3 downto 1));
            -- t13
            f3x <= f2x; f3y <= f2y; n3_p <= n2_p; n3_bt <= n2_bt; n3_mx <= n2_mx; n3_my <= n2_my; n3_es <= n2_es;
            if resize(unsigned(s_ruq), 5) < q_th then n3_arc <= '1'; else n3_arc <= '0'; end if;
            n3_s <= f_as('0' & f2x, ('0' & f2y) xor (n2_bt & x"000"), n2_bt);
            -- t14
            v_h  := n3_s(12);
            v_cx := n3_arc and v_h;
            v_cy := n3_arc and (v_h xor n3_bt);
            d4x  <= f3x xor (11 downto 0 => v_cx);
            d4y  <= f3y xor (11 downto 0 => v_cy);
            n4_cx <= v_cx; n4_cy <= v_cy; n4_mx <= n3_mx; n4_my <= n3_my; n4_arc <= n3_arc; n4_es <= n3_es; n4_hv <= not n3_p;
            if n3_p = '0' then
                v_e := f3y(10 downto 0) xor (10 downto 0 => not f3y(11));
            else
                v_e := f3x(10 downto 0) xor (10 downto 0 => not f3x(11));
            end if;
            v_g    := ('0' & v_e & '1') - ('0' & m_s);
            n4_top <= v_g(12);
            n4_sel <= v_e(10 downto 1);
            v_t    := m_s + (not (m_s(11 downto 2))) + 1;                       -- the first quarter of the free space is black
            n4_tb  <= v_t(11 downto 2);
            n4_hs  <= '0';
            if n3_s(11 downto 8) = (11 downto 8 => not v_h) then
                n4_hs <= n3_arc;
            end if;
            n4_v <= std_logic_vector(n3_s(7 downto 2) xor (7 downto 2 => not v_h));
            -- t15
            v_h   := not (n4_top xor n4_hv);
            n5_un <= not n4_arc and not n4_top;
            n5_bk <= '0';
            v_d   := ('0' & n4_sel) - ('0' & n4_tb);                             -- how far out from the black: the shadow gets lighter
            if n4_arc = '0' and n4_top = '0' then
                n5_bk <= v_d(10);
            end if;
            if n4_arc = '1' then
                n5_b <= n4_cy xor n4_my;
                n5_g <= n4_cx xor n4_mx;
            else
                n5_g <= v_h;
                if v_h = '1' then n5_b <= n4_mx; else n5_b <= n4_my; end if;
            end if;
            n5_arc <= n4_arc; n5_hs <= n4_hs; n5_es <= n4_es;
            if n4_arc = '1' then
                n5_v <= n4_v;
            else
                n5_v <= std_logic_vector(v_d(7 downto 2)) or (7 downto 2 => v_d(9) or v_d(8));
            end if;
        end if;
    end process;

    -- one over the width (2^20 / width): value and slope, t11 .. t13; with the tile it is at t16. Below 512 it is that of twice the width, and p_rib
    -- doubles what comes out
    k_m <= m_s(10 downto 0) & '0' when m_s(11 downto 9) = "000" else m_s;

    p_kc : process(clk)
        variable v_p : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            k1_f <= k_m(3 downto 0);
            v_p  := f_rowu(to_unsigned(0, 6), unsigned(s_kcq(4 downto 0)), k1_f)(9 downto 1);
            k2_p <= v_p(8 downto 4);
            k2_v <= unsigned(s_kcq(15 downto 5));
            k3_v <= k2_v - k2_p;
            k_sm <= k_sm(1 downto 0) & '0';
            if m_s(11 downto 9) = "000" then
                k_sm(0) <= '1';
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Distance and angle round the corner: eleven turns, each half as big as the one before; the length no longer changes after the sixth.
    -- A crossing (cd_t) keeps its two numbers, one in the length, one in the angle. cd_x(k), cd_y(k), cd_a(k) at t(15 + k)
    ---------------------------------------------------------------------------
    p_cor : process(clk)
        variable n    : std_logic;
        variable v_y  : unsigned(12 downto 0);
        variable v_yy, v_xx : unsigned(13 downto 0);
        variable v_g  : unsigned(12 downto 0);
    begin
        if rising_edge(clk) then
            cd_t <= cd_t(10 downto 0) & not n4_arc;
            if n4_arc = '0' and (n4_top xor n4_hv) = '0' then
                cd_x(0) <= '0' & d4y;
                cd_a(0) <= '0' & d4x;
            else
                cd_x(0) <= '0' & d4x;
                cd_a(0) <= '0' & d4y;
            end if;
            cd_y(0) <= "00" & d4y;
            -- the first turn always goes the same way
            v_g := (others => not cd_t(0));
            cd_x(1) <= cd_x(0) + (cd_y(0)(12 downto 0) and v_g);
            cd_y(1) <= cd_y(0) - ('0' & cd_x(0));
            if cd_t(0) = '1' then
                cd_a(1) <= cd_a(0);
            else
                cd_a(1) <= to_unsigned(C_AT(0), 13);
            end if;
            cd_l(7) <= cd_x(6);                                                -- (only the bits that are still used are kept)
            for i in 8 to 10 loop
                cd_l(i) <= cd_l(i - 1);
            end loop;
            for i in 1 to 10 loop
                n   := cd_y(i)(13);
                v_g := (others => not cd_t(i));
                if i < 6 then
                    v_yy := unsigned(shift_right(signed(cd_y(i)), i));
                    v_y  := v_yy(12 downto 0) and v_g;
                    cd_x(i + 1) <= f_as(cd_x(i), v_y, n and not cd_t(i));
                    v_xx := shift_right('0' & cd_x(i), i);
                elsif i = 6 then
                    v_xx := shift_right('0' & cd_x(6), 6);
                else
                    v_xx := resize(cd_l(i)(12 downto i), 14);
                end if;
                v_yy := f_as(cd_y(i), v_xx, not n);
                cd_y(i + 1) <= unsigned(resize(signed(v_yy(13 - i downto 0)), 14));
                v_y := to_unsigned(C_AT(i), 13) and v_g;
                cd_a(i + 1) <= f_as(cd_a(i), v_y, n and not cd_t(i));
            end loop;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Across the ribbon. t22, t23: -4096 .. 4096 from edge to edge of the tile; t24 .. t26: divided by the ribbon's width (4096 = its edge);
    -- t27: seam between two arcs that touch; t28, t29: which layer of the ribbon, shadow under the one on top.
    -- Its rim is an eighth of the half width, and at least 2 1/2 pixels: rb = one over the width, times a number that goes by the zoom
    ---------------------------------------------------------------------------
    p_rib : process(clk)
        variable v_a  : unsigned(13 downto 0);
        variable v_r  : signed(18 downto 0);
        variable v_q  : signed(17 downto 0);
        variable v_x  : std_logic_vector(8 downto 0);
        variable v_w  : unsigned(5 downto 0);
        variable v_b  : unsigned(5 downto 0);
        variable v_p  : unsigned(12 downto 0);
        variable v_rm : std_logic;
    begin
        if rising_edge(clk) then
            if cd_t(6) = '1' then
                v_a := '0' & cd_x(6);
                v22 <= (others => '0');
            else
                v_a := "000" & cd_x(6)(12 downto 2);
                v22 <= resize(cd_x(6)(12 downto 5), 9) + cd_x(6)(12 downto 8);
            end if;
            u22 <= ('0' & cd_x(6)) + v_a;
            u23 <= signed(u22 - v22 - 4096);
            -- u x kc / 256
            v_r  := f_rows(to_signed(0, 15), u23, unsigned(da23(3 downto 0)));
            w24  <= v_r(18 downto 4);
            u24  <= u23; kc24 <= unsigned(da23(10 downto 4)); sm24 <= da23(11);
            v_r  := f_rows(w24, u24, kc24(3 downto 0));
            w25  <= v_r(18 downto 4);
            u25  <= u24; kc25 <= kc24(6 downto 4); sm25 <= sm24;
            v_q  := f_rows(w25, u25, kc25);
            p26  <= v_q(17 downto 1);
            if sm25 = '1' then
                p26 <= v_q(16 downto 0);
            end if;
            -- the rim's width: t24 .. t27
            if da23(11) = '1' then kz24 <= unsigned(da23(10 downto 3)); else kz24 <= '0' & unsigned(da23(10 downto 4)); end if;
            v_p  := f_rowu(to_unsigned(0, 9), q_z2, kz24(3 downto 0));
            rb25 <= v_p(12 downto 4); kz25 <= kz24(7 downto 4);
            v_p  := f_rowu(rb25, q_z2, kz25);
            rb26 <= v_p(12 downto 4);
            rl27 <= rb26;
            if rb26(8) = '1' then
                ks27 <= "11";
            elsif rb26(7) = '1' then
                ks27 <= "10";
            elsif rb26(6) = '1' then
                ks27 <= "01";
            else
                ks27 <= "00"; rl27 <= to_unsigned(63, 9);
            end if;
            -- t27
            on27 <= '0';
            if p26(16 downto 12) = "00000" or p26(16 downto 12) = "11111" then
                on27 <= '1';
            end if;
            v_x := std_logic_vector(p26(11 downto 3)) xor (8 downto 0 => p26(16));
            v_w := unsigned(not s_dbq(11 downto 6));
            if s_dbq(2) = '1' and p26(16) = '0' and (v_x(8 downto 6) /= "111" or unsigned(v_x(5 downto 0)) < v_w) then
                v_x := "111" & std_logic_vector(v_w);
            end if;
            x27  <= v_x;
            es27 <= unsigned(s_dbq(15 downto 12)); b27 <= s_dbq(5); g27 <= s_dbq(4); ar27 <= s_dbq(3); bk27 <= s_dbq(0);
            -- the shadow of the ribbon on top, from about half the light up to all of it
            v_b  := unsigned(s_dbq(11 downto 6));
            lu27 <= (not v_b) - shift_right(v_b, 1);
            if s_dbq(1) = '0' or v_b >= 42 then
                lu27 <= (others => '0');
            end if;
            if cd_a(11)(12) = '0' then
                s27 <= cd_a(11)(11 downto 0);
            else
                s27 <= (others => not cd_a(11)(11));
            end if;
            -- t28
            v_rm := on27 and not s_sw(2);
            if rl27 < unsigned(not x27) then
                v_rm := '0';
            end if;
            if on27 = '0' then
                cl28 <= "111"; x28 <= "000000";
            elsif v_rm = '1' then
                cl28 <= "011";
                case ks27 is
                    when "00"   => x28 <= x27(5 downto 0);
                    when "01"   => x28 <= x27(6 downto 1);
                    when "10"   => x28 <= x27(7 downto 2);
                    when others => x28 <= x27(8 downto 3);
                end case;
            else
                cl28 <= "001"; x28 <= x27(8 downto 3);
            end if;
            lu28 <= lu27;
            if on27 = '0' then
                lu28 <= (others => '0');                                      -- (no shadow on the empty ground)
            end if;
            bk28 <= bk27;
            -- t29
            cl29 <= cl28;
            if cl28 = "001" and ac28(15) = '0' and unsigned(ac28(14 downto 12)) < q_n2v then
                cl29 <= "010";                                                -- where the second knot may lie
            end if;
            x29  <= x28; lu29 <= lu28; bk29 <= bk28;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The colour that runs along the ribbon, 1024 = the whole palette: by the number of tiles from the panel's corner, evenly from one end of a
    -- strand to the other
    ---------------------------------------------------------------------------
    p_col : process(clk)
        variable v_1, v_d : std_logic;
        variable v_b : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            if ar27 = '1' then v_1 := g27; else v_1 := not b27; end if;
            v_d := b27 xor v_1;
            e28(11 downto 8) <= es27 + unsigned'("" & (b27 and v_1));
            e28(7 downto 0)  <= (s27(11 downto 4) xor (7 downto 0 => not v_1)) and (7 downto 0 => v_d);
            if ar27 = '1' then
                q28 <= ('0' & s27(11 downto 5)) + s27(11 downto 7);
            elsif g27 = '1' then
                q28 <= to_unsigned(160, 8);
            else
                q28 <= (others => '0');
            end if;
            case q_d3 is
                when "00"   => v_b := "11" & not e28(11 downto 4);
                when "01"   => v_b := "00" & e28(11 downto 4);
                when others => v_b := e28(11 downto 2);
            end case;
            pa29 <= e28(10 downto 1) + v_b;
            qr29 <= q28 + q_rn;
            ph30 <= pa29 + qr29;
        end if;
    end process;

    q_n2v <= ('0' & q_n2) + 1;
    q_n3  <= "10" when q_n2 = 0 else "01";
    q_ds3 <= q_des(2 downto 0) + (q_des(1 downto 0) & '0');
    with to_integer(q_des) select q_d3 <=
        "00" when 0 | 3 | 6 | 9,
        "01" when 1 | 4 | 7 | 10,
        "10" when others;

    ---------------------------------------------------------------------------
    -- The second knot: 2 x n2 strands in the ribbon's own plane, fm of its tiles to one of the page's, straight corners.
    --   t28 along, across   t29 its lattice   t31 rule   t32 .. t34 as p_tile   t35 where the strand's near end lies, one over the distance
    --   from the corner   t36, t37 layer and steps of colour
    ---------------------------------------------------------------------------
    p_k2 : process(clk)
        variable v_y  : signed(13 downto 0);
        variable v_a, v_b : signed(15 downto 0);
        variable v_w  : unsigned(4 downto 0);
        variable v_af, v_cc : unsigned(2 downto 0);
        variable v_c  : unsigned(3 downto 0);
        variable v_e  : unsigned(9 downto 0);
        variable v_g  : unsigned(8 downto 0);
        variable v_t, v_cut, v_h, v_x, v_f : std_logic;
        variable v_m  : unsigned(10 downto 0);
        variable v_x8 : unsigned(7 downto 0);
        variable v_n  : unsigned(8 downto 0);
        variable v_p  : unsigned(12 downto 0);
    begin
        if rising_edge(clk) then
            -- t28 .. t32: a ribbon that the camera makes narrow shows less of its knot: over 46 pixels of its width the strands get thinner, their
            -- rims go, and the dark between them gets light (e30, 0 .. 255). None below 64: no hairlines
            v_n   := ('0' & q_z2) + ('0' & not unsigned(s_dmq(7 downto 0)));
            ld28  <= v_n(7 downto 0) and (7 downto 0 => v_n(8));
            v_p   := f_rowu(to_unsigned(0, 9), q_f2, ld28(3 downto 0));
            e29   <= v_p(12 downto 3); ld29 <= ld28(7 downto 4);
            v_p   := f_rowu(e29(9 downto 1), q_f2, ld29);
            e30   <= (v_p(6 downto 0) & e29(0)) or (7 downto 0 => v_p(7));
            w2_31 <= ('0' & q_w2) - ("00" & e30(7 downto 1));
            t3_31 <= ('0' & e30(7 downto 1)) - e30(7 downto 3);
            w2_l  <= f_min64(w2_31);
            t2r_l <= q_t2r - t3_31;
            t2o_l <= q_t2o - t3_31;
            -- t27, t28: across / .8375 (S9: as it is), times n2 / 2, from the lower edge
            v_y  := p26(13 downto 0);
            if s_sw(2) = '1' then
                y27 <= v_y;
            else
                y27 <= v_y + shift_right(v_y, 3) + shift_right(v_y, 4);
            end if;
            v_a := (others => '0');
            v_b := (others => '0');
            if q_n2 = 3 then
                v_a := resize(y27 & '0', 16);
            elsif q_n2 /= 0 then
                v_a := resize(y27, 16);
            end if;
            if q_n2(0) = '0' then
                v_b := resize(y27(13 downto 1), 16);
            end if;
            v_a  := v_a + v_b;
            ac28 <= (v_a(15 downto 11) + signed(resize(q_n2v, 5))) & v_a(10 downto 0);
            al28 <= f_rowu(to_unsigned(0, 13), s27, q_fm)(16 downto 1);
            zx29 <= signed('0' & al28) + resize(ac28, 17);
            zy29 <= signed('0' & al28) - resize(ac28, 17);
            -- t30
            ci30 <= unsigned(zx29(15 downto 12) - zy29(15 downto 12));
            ai30 <= unsigned(zx29(16 downto 12) + zy29(16 downto 12) + 1);
            z30x <= unsigned(zx29(11 downto 1));
            z30y <= unsigned(zy29(11 downto 1));
            -- t31
            z31x <= z30x; z31y <= z30y; ci31 <= ci30;
            ed31 <= '0';
            if ci30 = 0 or ci30 = q_n2v & '0' or ai30 = 0 or ai30 = q_fm & '0' then
                ed31 <= '1';
            end if;
            v_w := ai30 - q_fm;
            gt_p(31) <= '0';
            eq_p(31) <= '0';
            af31 <= ai30(3 downto 0);
            if v_w = 0 then
                eq_p(31) <= '1';
            elsif ai30 > q_fm then
                gt_p(31) <= '1';
                af31 <= (q_fm(2 downto 0) & '0') - ai30(3 downto 0);
            end if;
            if ai30 > q_fm then
                v_af := (q_fm(1 downto 0) & '0') - ai30(2 downto 0);
            else
                v_af := ai30(2 downto 0);
            end if;
            v_c  := f_cc(q_n2, ci30(2 downto 0));
            v_cc := v_c(2 downto 0);
            v31  <= ((v_af + (v_af(0) & "00")) + (v_cc + (v_cc(1 downto 0) & '0')) + q_ds3) xor v_c(3 downto 1) xor ((v_af(1) and not v_af(0)) & '0' & v_af(0));
            bx31 <= v_af(0) xor v_cc(0) xor q_des(0);
            h31  <= not (ci30(1) xor ai30(1) xor ai30(0) xor (ci30(0) and ai30(0)));
            -- t32
            z32x <= z31x; z32y <= z31y; h32 <= h31; ci32 <= ci31; af32 <= af31;
            v_cut := ed31;
            if v31 < q_th2 then
                v_cut := '1';
            end if;
            v_t   := ed31 or bx31;
            a32   <= v_cut;
            bt32  <= v_t;
            s32   <= f_as('0' & z31x, ('0' & z31y) xor (v_t & "00000000000"), v_t);
            -- t33
            v_h  := s32(11);
            v_x  := a32 and v_h;
            v_f  := a32 and (v_h xor bt32);
            cx33 <= v_x; cy33 <= v_f; a33 <= a32; h33 <= h32; ci33 <= ci32; af33 <= af32;
            d33x <= z32x xor (10 downto 0 => v_x);
            d33y <= z32y xor (10 downto 0 => v_f);
            m33  <= s32(10 downto 0) xor (10 downto 0 => v_h);                  -- (cut: the distance from the corner)
            if h32 = '1' then
                v_e := z32y(9 downto 0) xor (9 downto 0 => not z32y(10));
            else
                v_e := z32x(9 downto 0) xor (9 downto 0 => not z32x(10));
            end if;
            v_g   := ('0' & v_e(9 downto 2)) - ('0' & w2_l);
            g33   <= v_g(8 downto 2);
            -- t34
            v_h  := not a33 and not (g33(8) xor h33);
            hh34 <= v_h; a34 <= a33; cx34 <= cx33; cy34 <= cy33; ci34 <= ci33; af34 <= af33;
            m34  <= m33;
            if v_h = '1' then
                op34 <= d33x; ua34 <= d33y;
            else
                op34 <= d33y; ua34 <= d33x;
            end if;
            lt34 <= '0';
            if d33y < d33x then
                lt34 <= '1';
            end if;
            sc34 <= f_sh(g33(7 downto 2));
            if a33 = '1' or g33(8) = '1' then
                sc34 <= x"0";
            end if;
            -- t35
            op35 <= op34; sc35 <= sc34; ci35 <= ci34; af35 <= af34;
            rc35 <= unsigned(s_rcq(10 downto 0));
            if a34 = '1' then v_m := m34; else v_m := ua34; end if;
            u35 <= signed((not v_m(10)) & v_m(9 downto 0));
            if a34 = '1' then
                sd35 <= not lt34;
                if lt34 = '1' then fa35 <= cy34; else fa35 <= cx34; end if;
            else
                sd35 <= hh34;
                fa35 <= op34(10);
            end if;
            gt_p(35 downto 32) <= gt_p(34 downto 31);
            eq_p(35 downto 32) <= eq_p(34 downto 31);
            -- t36
            sc36 <= sc35; sd36 <= sd35;
            v_x8 := unsigned(u35(9 downto 2)) xor (7 downto 0 => u35(10));
            x36  <= v_x8(7 downto 3);
            la36 <= "00";
            if v_x8 < w2_l then
                if v_x8 < t2r_l then
                    la36 <= "01";
                elsif v_x8 < t2o_l then
                    la36 <= "10";
                else
                    la36 <= "11";
                end if;
            end if;
            if (fa35 xor gt_p(35)) = '1' and eq_p(35) = '0' then
                aa36 <= af35;
            else
                aa36 <= af35 - 1;
            end if;
            v_c  := ci35 + (not ('0' & q_n2v)) + unsigned'("" & not (sd35 xor fa35));
            cc36 <= v_c(2 downto 0) xor (2 downto 0 => v_c(3));
            -- t37
            la37 <= la36; x37 <= x36; sc37 <= sc36;
            st37 <= resize(shift_right(f_t6(C_CA, aa36) + f_t6(C_CC, sd36 & cc36), 1), 5);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The third knot, two or four strands in the plane of a strand of the second, no breaks.
    --   t36 .. t38 along the strand (ratio of the two distances) and across   t40 its lattice   t42 edges   t43 .. t46 as p_tile
    ---------------------------------------------------------------------------
    p_k3 : process(clk)
        variable v_r  : unsigned(15 downto 0);
        variable v_q  : unsigned(14 downto 0);
        variable v_s  : signed(15 downto 0);
        variable v_a, v_b : unsigned(12 downto 0);
        variable v_x, v_f, v_h : std_logic;
        variable v_e  : unsigned(7 downto 0);
        variable v_g  : unsigned(8 downto 0);
        variable v_m  : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            v_r  := f_rowu(to_unsigned(0, 12), op35, rc35(3 downto 0));
            t36  <= v_r(15 downto 4);
            op36 <= op35; rc36 <= rc35(10 downto 4);
            v_r  := f_rowu(t36, op36, rc36(3 downto 0));
            t37  <= v_r(15 downto 4);
            op37 <= op36; rc37 <= rc36(6 downto 4);
            v_q  := f_rowu(t37, op37, rc37);
            s38  <= v_q(11 downto 1);
            u36  <= u35;
            v_s  := f_rows(to_signed(0, 12), u36, q_cn(3 downto 0));
            c37  <= v_s(15 downto 4); u37 <= u36;
            v_s  := f_rows(c37, u37, q_cn(7 downto 4));
            c38  <= v_s(15 downto 2);
            -- t39
            c39  <= (c38(13 downto 10) + signed(resize(q_n3, 4))) & c38(9 downto 0);
            case to_integer(q_f3) is
                when 1      => v_a := (others => '0');
                when 2 | 3  => v_a := '0' & s38 & '0';
                when others => v_a := s38 & "00";
            end case;
            v_b := (others => '0');
            if q_f3(0) = '1' then
                v_b := "00" & s38;
            end if;
            al39 <= v_a + v_b;
            -- t40
            y40x <= ('0' & al39) + unsigned(c39);
            y40y <= ('0' & al39) - unsigned(c39);
            in_p <= in_p(45 downto 40) & '0';
            if unsigned(c39(13 downto 11)) < q_n3 then
                in_p(40) <= '1';
            end if;
            -- t41
            cj41 <= y40x(13 downto 11) - y40y(13 downto 11);
            aj41 <= ('0' & y40x(13 downto 11)) + (y40y(13) & y40y(13 downto 11)) + 1;
            y41x <= y40x(10 downto 2);
            y41y <= y40y(10 downto 2);
            -- t42
            y42x <= y41x; y42y <= y41y;
            ed42 <= '0';
            if cj41 = 0 or cj41 = q_n3 & '0' or aj41 = 0 or aj41 = q_f3 & '0' then
                ed42 <= '1';
            end if;
            h42  <= not (cj41(1) xor aj41(1) xor aj41(0) xor (cj41(0) and aj41(0)));
            ge42 <= '0';
            if y41x >= y41y then
                ge42 <= '1';
            end if;
            -- t43
            v_x  := ed42 and ge42;
            v_f  := ed42 and not ge42;
            d43x <= y42x xor (8 downto 0 => v_x);
            d43y <= y42y xor (8 downto 0 => v_f);
            ed43 <= ed42; h43 <= h42;
            if h42 = '1' then
                v_e := y42y(7 downto 0) xor (7 downto 0 => not y42y(8));
            else
                v_e := y42x(7 downto 0) xor (7 downto 0 => not y42x(8));
            end if;
            v_g   := ('0' & v_e) - ('0' & w3_l);
            g43   <= v_g(8 downto 2);
            -- t44
            v_h  := not ed43 and not (g43(8) xor h43);
            m44  <= d43x + d43y;
            if v_h = '1' then ua44 <= d43y; else ua44 <= d43x; end if;
            ed44 <= ed43;
            sd44 <= v_h;
            if ed43 = '1' and d43y >= d43x then
                sd44 <= '1';
            end if;
            sk44 <= f_sh(g43(7 downto 2));
            if ed43 = '1' or g43(8) = '1' then
                sk44 <= x"0";
            end if;
            -- t45
            if ed44 = '1' then v_m := m44; else v_m := ua44; end if;
            x45  <= v_m(7 downto 0) xor (7 downto 0 => not v_m(8));
            sd45 <= sd44; sk45 <= sk44;
            -- t46
            on46 <= '0';
            if x45 < w3_l then
                on46 <= in_p(45);
            end if;
            x46  <= x45(7 downto 2);
            sd46 <= sd45; sk46 <= sk45;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- What is seen. t46 the layer   t47 its shade   t48, t49 sums of logs (64 = an octave), its place in the palette   t50 colour + shade
    -- t51 back from the logs   t52 = C_E. U on the even pixels, V on the odd ones
    ---------------------------------------------------------------------------
    j_2 <= '1' when s_d2q(8 downto 6) = "010" and s_deq(15 downto 14) /= "00" else '0';                        -- a strand of the second knot
    j_3 <= '1' when j_2 = '1' and s_deq(15) = '0' and on46 = '1' else '0';                                      -- one of the third on it

    p_see : process(all)
    begin
        if j_2 = '0' then
            j_xa <= s_d2q(8 downto 0);
        elsif s_deq(15) = '1' then
            j_xa <= "1110000" & s_deq(14) & not s_deq(14);
        elsif j_3 = '1' then
            j_xa <= "110" & std_logic_vector(x46);
        else
            j_xa <= "10" & in_p(46) & s_deq(13 downto 9) & '0';
        end if;

        -- six colours, each even over three quarters of its share, then turning into the next; rim; ground
        if kd48(1) = '1' then
            j_pa <= "11011111";
        elsif kd48(0) = '1' then
            j_pa <= "11000000";
        else
            j_pa <= t48(11 downto 9) & "00000";
            if t48(8 downto 7) = "11" then
                j_pa(4 downto 0) <= t48(5 downto 1) or (4 downto 0 => t48(6));
            end if;
        end if;

        j_ya <= ya50(8 downto 0) or (8 downto 0 => ya50(9) or bk50);
        j_ca <= ca50(8 downto 0) or (8 downto 0 => ca50(9) or bk50);
    end process;

    p_mix : process(clk)
        variable v_gr : std_logic;
        variable v_s  : unsigned(4 downto 0);
        variable v_l  : unsigned(4 downto 0);
        variable v_p  : unsigned(9 downto 0);
        variable v_c  : signed(9 downto 0);
        variable v_n  : unsigned(8 downto 0);
        variable v_r  : unsigned(12 downto 0);
        variable v_g  : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            -- t42 .. t45: the same for the third knot, over 34 pixels of a strand's width; the camera's light
            v_n  := ('0' & q_z3) + ('0' & not unsigned(s_dmq(15 downto 8)));
            ld42 <= v_n(7 downto 0) and (7 downto 0 => v_n(8));
            v_n(6 downto 0) := ('0' & q_wl) - ('0' & unsigned(s_dmq(15 downto 10)));
            lc42 <= v_n(5 downto 1) and (4 downto 0 => not v_n(6));
            v_r  := f_rowu(to_unsigned(0, 9), q_f3x, ld42(3 downto 0));
            e43  <= v_r(12 downto 4); ld43 <= ld42(7 downto 4);
            v_r  := f_rowu(e43, q_f3x, ld43);
            e44  <= v_r(7 downto 0) or (7 downto 0 => v_r(9) or v_r(8));
            w3_l <= f_min64(('0' & q_w3) - ("00" & e44(7 downto 1)));
            -- t47 (the light and the way out go by the ribbon's width a few pixels further on)
            ll47 <= ('0' & unsigned(s_d1q(15 downto 10))) + lc42;
            lg47 <= (others => '0');                                         -- the dark between the strands gets lighter there
            if j_2 = '0' and (s_d2q(8 downto 6) = "001" or s_d2q(8 downto 6) = "010") then
                lg47 <= unsigned(s_d2q(15 downto 10)) & "00";
            elsif j_2 = '1' and s_deq(15) = '0' and j_3 = '0' then
                lg47 <= e44;
            end if;
            v_gr := '0';
            if s_d2q(8 downto 6) = "111" and s_d2q(0) = '0' then
                v_gr := '1';
            end if;
            kd47 <= v_gr & '0';
            if s_d2q(8 downto 6) = "011" or (s_d2q(8 downto 6) = "111" and s_d2q(0) = '1') or (j_2 = '1' and s_deq(15) = '1') then
                kd47(0) <= '1';
            end if;
            v_s := (others => '0');
            v_l := (others => '0');
            if j_2 = '1' then
                v_s := unsigned(s_deq(4 downto 0));
                v_l := '0' & unsigned(s_deq(8 downto 5));
            end if;
            if j_3 = '1' then
                ps47 <= v_s + (sd46 & not sd46 & sd46 & not sd46 & sd46);        -- 10 or 21 of 32
            else
                ps47 <= v_s;
            end if;
            lb47 <= v_l + (sk46 and (3 downto 0 => j_3));
            bk47 <= (s_d2q(9) and not v_gr);
            if (j_2 = '1' and s_deq(8 downto 5) = "1111") or (j_3 = '1' and sk46 = 15) then
                bk47 <= '1';
            end if;
            -- t48
            v_g  := ("00" & unsigned(s_xtq)) - ("00" & lg47);
            la48 <= v_g(7 downto 0) and (7 downto 0 => not v_g(9));
            lb48 <= ('0' & lb47 & "00") + ll47; bk48 <= bk47; kd48 <= kd47;
            v_p  := (unsigned(s_d1q(9 downto 5)) + ps47) & unsigned(s_d1q(4 downto 0));
            t48  <= ('0' & v_p & '0') + v_p;
            -- t49, t50
            l49  <= ('0' & la48) + ('0' & lb48);
            bk49 <= bk48;
            ya50 <= ('0' & l49) + (unsigned(s_pyq) & '0');
            ca50 <= ('0' & l49) + (unsigned(s_pcq(6 downto 0)) & "00");
            sg50 <= s_pcq(7);
            bk50 <= bk49;
            sg51 <= sg50;
            -- t52
            uv_p(51 downto 49) <= uv_p(50 downto 48);
            uv_p(48) <= not uv_p(48);
            if a_st(5) = '1' then
                uv_p(48) <= '0';
            end if;
            s_ey <= unsigned(s_exy) & "00";
            v_c  := ((signed('0' & s_exc) xor (8 downto 0 => sg51)) + signed'('0' & sg51)) & '0';
            if uv_p(51) = '0' then
                s_eu <= v_c;
            else
                s_ev <= v_c;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The processor. Four clocks an instruction: address of the instruction, instruction, address of the number, number; it is used in the
    -- first clock of the next one, which waits while a multiplication (32 or 30) or a shift (2 a place) runs. Starts over at every field start.
    -- It stands still in its first clock while the engine reads words from its memory (c_hold = '1'; l_rd says that l_adr is taken in this clock).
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

    c_ad(9) <= '1';
    c_ad(8 downto 7) <= unsigned(c_ir(8 downto 7));
    c_ad(6 downto 5) <= unsigned(c_ir(6 downto 5) or (c_xr(6 downto 5) and (6 downto 5 => c_ir(11) and c_ir(10))));
    c_ad(4 downto 2) <= unsigned(c_ir(4 downto 2) or (c_xr(4 downto 2) and (4 downto 2 => c_ir(11) and c_ir(10))));
    c_ad(1) <= c_ir(1) or (c_ir(11) and c_xr(1));
    c_ad(0) <= c_ir(0) or (c_ir(10) and c_xr(0));
    c_ng    <= c_ir(13) and not c_ir(15) and not c_ir(14);                -- sub
    c_gr    <= c_hold when c_ph = 0 else '0';
    l_rd    <= c_gr;
    c_ra    <= l_adr when c_gr = '1' else c_ad when c_ph(1) = '1' else c_pc;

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
                when 6      => c_in <= std_logic_vector(c_qq);
                when 7      => c_in <= '0' & registers_in(7) & "00000";
                when 8      => c_in <= x"000" & '0' & s_cls;
                when 9      => c_in <= x"000" & "00" & s_slow & not s_slow;
                when 10     => c_in <= s_sw(3 downto 0) & x"000";               -- S10 S9 S8 S7
                when 11     => c_in <= s_tbq;                                 -- the tables, at the index register
                when others => c_in <= (others => '-');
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
                            c_ph <= '0' & not c_hold;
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
            -- a multiplication's other number; after "mul" the product's low half is left in it
            if c_ph = 3 and c_ir(15 downto 14) = "01" and c_ir(12) = '0' then
                c_qq <= unsigned(c_a(15 downto 0));
            elsif c_cnt(0) = '1' and c_mu = '1' then
                c_qq <= c_a(0) & c_qq(15 downto 1);
            end if;
        end if;
    end process;

    -- what it hands out (.out name i j: c_ow and c_ir(i) and c_ir(j), i in 8 .. 5, j in 4 .. 0)
    w_x   <= c_ow and c_ir(8) and c_ir(4);
    w_ka  <= c_ow and c_ir(8) and c_ir(3);
    w_go  <= c_ow and c_ir(8) and c_ir(2);
    w_fc  <= c_ow and c_ir(8) and c_ir(1);
    w_dx  <= c_ow and c_ir(8) and c_ir(0);
    w_tp  <= c_ow and c_ir(7) and c_ir(2);
    w_tx  <= c_ow and c_ir(7) and c_ir(1);
    w_tw  <= c_ow and c_ir(7) and c_ir(0);
    w_c   <= c_ow and c_ir(6) and c_ir(4);
    w_b   <= c_ow and c_ir(6) and c_ir(3);
    w_a   <= c_ow and c_ir(6) and c_ir(2);
    w_rn  <= c_ow and c_ir(6) and c_ir(1);
    w_sy  <= c_ow and c_ir(6) and c_ir(0);
    w_e   <= c_ow and c_ir(5) and c_ir(1);
    w_d   <= c_ow and c_ir(5) and c_ir(0);
    w_z2  <= c_ow and c_ir(5) and c_ir(2);
    w_z3  <= c_ow and c_ir(5) and c_ir(3);

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if w_x  = '1' then c_xr <= std_logic_vector(c_a(7 downto 0)); end if;
            if w_fc = '1' then s_fc <= unsigned(c_a(12 downto 0)); end if;
            if w_dx = '1' then q_dx <= unsigned(c_a(15 downto 0)); end if;
            if w_sy = '1' then q_sy <= unsigned(c_a(15 downto 3)); end if;
            if w_rn = '1' then q_rn <= unsigned(c_a(15 downto 6)); end if;
            if w_a  = '1' then q_des <= unsigned(c_a(3 downto 0)); q_th <= unsigned(c_a(8 downto 4)); q_th2 <= unsigned(c_a(11 downto 9)); end if;
            if w_b  = '1' then q_fm <= unsigned(c_a(3 downto 0)); q_f3 <= unsigned(c_a(6 downto 4)); q_n2 <= unsigned(c_a(8 downto 7)); q_wl <= unsigned(c_a(15 downto 10)); end if;
            if w_c  = '1' then q_w2 <= unsigned(c_a(15 downto 8)); q_t2r <= unsigned(c_a(7 downto 0)); end if;
            if w_d  = '1' then q_f2 <= unsigned(c_a(15 downto 8)); q_t2o <= unsigned(c_a(7 downto 0)); end if;
            if w_e  = '1' then q_w3 <= unsigned(c_a(15 downto 8)); q_cn <= unsigned(c_a(7 downto 0)); end if;
            if w_z2 = '1' then q_z2 <= unsigned(c_a(7 downto 0)); end if;
            if w_z3 = '1' then q_f3x <= unsigned(c_a(15 downto 8)); q_z3 <= unsigned(c_a(7 downto 0)); end if;
            -- a table's next place
            if w_ka = '1' then
                k_wa <= unsigned(c_a(9 downto 0));
            elsif w_tw = '1' or w_tx = '1' or w_tp = '1' then
                k_wa <= k_wa + 1;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Output: luma x 11/16 of the range (white 767), [1 2 1] / 4, black / neutral outside the line
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_y  : unsigned(13 downto 0);
        variable v_s  : unsigned(11 downto 0);
        variable v_c  : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            -- C_E + 1
            if p_av(C_E) = '1' then                                       -- (outside the line the last pixel stays)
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
