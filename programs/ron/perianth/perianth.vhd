-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- PERIANTH: one large flower, seen from above, on a black or a white ground. Its petals stand in whorls round a heart of
-- florets; every knob is a state of the flower (how far open, turned how far, which petal, how many petals, which colours,
-- which kind of flower), so each can be driven by a ramp.
--
-- The picture is computed a pixel at a time, without a frame store:
--   t8 .. t21   the pixel's place (sixteenths of a line of a 1080-line picture) -> log2 of its radius (L, 2048 an octave) and
--               its angle (th, 16384 a turn), by a logarithm table and an arc tangent / correction table.
--   t22 .. t29  two rows of petals ("lattices" A and B, B half a place on and part of a whorl further in) in (angle, log
--               radius): the pixel's place across a petal's place reads that row's outline (depth below the tips' circle, 64
--               points a place, with the step to the next), from tables the once-a-field processor writes. Inside the
--               heart's circle the same circuit runs with fixed numbers and a fixed table: the florets.
--   t30 .. t38  which whorl of each row covers the pixel (the nearer to the middle lies on top), how far the edge of the
--               next whorl above is (slant corrected, and beside a petal the room to the next); the nearer of the two
--               edges gives the shade.
--   t33 .. t41  the place along the petal (1/32 whorl from its tip) -> its curl, the heart's dome, the tilt across the
--               petal; the light on that surface from where the light stands. An edge's last pixel goes over into the
--               shade under it.
--   t42 .. t51  shade x light; the petal's colour along its length (a table the processor writes), the camera's colour
--               mixed in, the ground. The colour difference is worked out on every other pixel (Cb on even, Cr on odd).
-- Every stage is one clock later than its name (the pixel's place starts a clock late, the output has no pad stage).
-- The once-a-field processor (16-bit accumulator machine, 4 clocks an instruction) reads the knobs, lets them glide, and
-- writes 22 numbers and the hidden bank of the tables; at the next field's start it hands them over and the banks change.
--
-- Latency 56 clocks. The tables between "-- [[[" and "-- ]]]" and the processor's program are put in by .corolla_work/gen.py
-- from .corolla_work/prog.s, keys.py and model.py (the pixel path in integers, which this circuit follows number for number).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture perianth of program_top is

    constant C_E   : natural := 51;            -- the picture's last stage
    constant C_LAT : natural := C_E + 5;       -- data_in -> data_out, a multiple of 4 (TOML: processing_delay_clks):
                                               -- every stage is one clock later than its name, the output is at C_E + 4
    constant C_PMA : natural := 10;            -- the processor's program: 2 ** C_PMA words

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

    -- the ordered dither, 4 x 4
    function f_bay(y, x : unsigned(1 downto 0)) return unsigned is
        variable v : std_logic_vector(3 downto 0);
    begin
        v := std_logic_vector(y) & std_logic_vector(x);
        case v is
            when "0000" => return to_unsigned(0, 4);
            when "0001" => return to_unsigned(8, 4);
            when "0010" => return to_unsigned(2, 4);
            when "0011" => return to_unsigned(10, 4);
            when "0100" => return to_unsigned(12, 4);
            when "0101" => return to_unsigned(4, 4);
            when "0110" => return to_unsigned(14, 4);
            when "0111" => return to_unsigned(6, 4);
            when "1000" => return to_unsigned(3, 4);
            when "1001" => return to_unsigned(11, 4);
            when "1010" => return to_unsigned(1, 4);
            when "1011" => return to_unsigned(9, 4);
            when "1100" => return to_unsigned(15, 4);
            when "1101" => return to_unsigned(7, 4);
            when "1110" => return to_unsigned(13, 4);
            when others => return to_unsigned(5, 4);
        end case;
    end function;

    -- an outline's slant: code (7 a halving) -> the factor x 16 that turns the distance down the page into the distance to the edge
    type t_cs4 is array (0 to 31) of natural;
    constant C_CS4 : t_cs4 := (
        -- [[[ CS4
        15, 14, 13, 12, 11, 10, 9, 8, 7, 7, 6, 5, 5, 4, 4, 4, 3, 3, 3, 2, 2, 2, 2, 2, 2, 1, 1, 1, 1, 1, 1, 1
        -- ]]]
    );
    function f_cs4(c : unsigned(4 downto 0)) return unsigned is
    begin
        return to_unsigned(C_CS4(to_integer(c)), 4);
    end function;

    -- how much of the edge's last pixel is the petal: (tm x 2^ex) / 1024, at most 16; ex 15 = a whorl is under a pixel
    function f_a16(tm : unsigned(11 downto 0); ex : unsigned(3 downto 0)) return unsigned is
        variable q : unsigned(11 downto 0);
        variable r : unsigned(4 downto 0);
    begin
        q := (others => '0');
        case to_integer(ex) is
            when 0      => q(1 downto 0)  := tm(11 downto 10);
            when 1      => q(2 downto 0)  := tm(11 downto 9);
            when 2      => q(3 downto 0)  := tm(11 downto 8);
            when 3      => q(4 downto 0)  := tm(11 downto 7);
            when 4      => q(5 downto 0)  := tm(11 downto 6);
            when 5      => q(6 downto 0)  := tm(11 downto 5);
            when 6      => q(7 downto 0)  := tm(11 downto 4);
            when 7      => q(8 downto 0)  := tm(11 downto 3);
            when 8      => q(9 downto 0)  := tm(11 downto 2);
            when 9      => q(10 downto 0) := tm(11 downto 1);
            when 10     => q := tm;
            when others => q := (others => '1');
        end case;
        if q(11 downto 4) /= 0 then
            r := to_unsigned(16, 5);
        else
            r := '0' & q(3 downto 0);
        end if;
        return r;
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r16 is array (0 to 255) of std_logic_vector(15 downto 0);
    type t_m16 is array (0 to 511) of std_logic_vector(15 downto 0);
    type t_pm  is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);

    -- 2048 log2(1 + i / 256) (11 bits) & the step to the next (4)
    signal r_lg : t_r16 := (
        -- [[[ LG
        x"000C", x"00CB", x"017B", x"022C", x"02EB", x"039B", x"044C", x"050B",
        x"05BB", x"066B", x"071B", x"07CB", x"087B", x"092B", x"09DB", x"0A8B",
        x"0B3B", x"0BEB", x"0C9B", x"0D4A", x"0DEB", x"0E9B", x"0F4A", x"0FEB",
        x"109A", x"113B", x"11EA", x"128B", x"133A", x"13DA", x"147B", x"152A",
        x"15CA", x"166A", x"170B", x"17BA", x"185A", x"18FA", x"199A", x"1A3A",
        x"1ADA", x"1B7A", x"1C1A", x"1CBA", x"1D59", x"1DEA", x"1E8A", x"1F2A",
        x"1FC9", x"205A", x"20FA", x"2199", x"222A", x"22CA", x"2369", x"23FA",
        x"2499", x"2529", x"25BA", x"2659", x"26E9", x"277A", x"2819", x"28A9",
        x"293A", x"29D9", x"2A69", x"2AF9", x"2B89", x"2C19", x"2CA9", x"2D39",
        x"2DC9", x"2E59", x"2EE9", x"2F79", x"3009", x"3099", x"3129", x"31B8",
        x"3239", x"32C9", x"3359", x"33E8", x"3469", x"34F9", x"3588", x"3609",
        x"3699", x"3728", x"37A9", x"3838", x"38B9", x"3948", x"39C9", x"3A58",
        x"3AD8", x"3B59", x"3BE8", x"3C68", x"3CE9", x"3D78", x"3DF8", x"3E78",
        x"3EF9", x"3F88", x"4008", x"4088", x"4108", x"4188", x"4208", x"4288",
        x"4308", x"4388", x"4408", x"4488", x"4508", x"4588", x"4608", x"4688",
        x"4708", x"4787", x"47F8", x"4878", x"48F8", x"4978", x"49F7", x"4A68",
        x"4AE8", x"4B67", x"4BD8", x"4C58", x"4CD7", x"4D48", x"4DC7", x"4E38",
        x"4EB7", x"4F28", x"4FA7", x"5018", x"5097", x"5108", x"5187", x"51F8",
        x"5277", x"52E7", x"5358", x"53D7", x"5447", x"54B8", x"5537", x"55A7",
        x"5617", x"5688", x"5707", x"5777", x"57E7", x"5857", x"58C7", x"5938",
        x"59B7", x"5A27", x"5A97", x"5B07", x"5B77", x"5BE7", x"5C57", x"5CC7",
        x"5D37", x"5DA7", x"5E17", x"5E87", x"5EF6", x"5F57", x"5FC7", x"6037",
        x"60A7", x"6117", x"6186", x"61E7", x"6257", x"62C7", x"6337", x"63A6",
        x"6407", x"6477", x"64E6", x"6547", x"65B7", x"6626", x"6687", x"66F6",
        x"6757", x"67C7", x"6836", x"6897", x"6906", x"6967", x"69D6", x"6A37",
        x"6AA6", x"6B07", x"6B76", x"6BD7", x"6C46", x"6CA6", x"6D07", x"6D76",
        x"6DD7", x"6E46", x"6EA6", x"6F07", x"6F76", x"6FD6", x"7036", x"7097",
        x"7106", x"7166", x"71C6", x"7227", x"7296", x"72F6", x"7356", x"73B6",
        x"7416", x"7477", x"74E6", x"7546", x"75A6", x"7606", x"7666", x"76C6",
        x"7726", x"7786", x"77E6", x"7846", x"78A6", x"7906", x"7966", x"79C6",
        x"7A26", x"7A86", x"7AE6", x"7B46", x"7BA6", x"7C06", x"7C66", x"7CC5",
        x"7D16", x"7D76", x"7DD6", x"7E36", x"7E96", x"7EF5", x"7F46", x"7FA6"
        -- ]]]
    );
    -- by the difference of the two logarithms: the angle inside an eighth of a turn, less 1 (11 bits) & its step down (5)
    signal r_an : t_r16 := (
        -- [[[ AN
        x"FFFC", x"FC7C", x"F8FD", x"F55C", x"F1DC", x"EE5C", x"EADC", x"E75C",
        x"E3DC", x"E05B", x"DCFC", x"D97B", x"D61B", x"D2BB", x"CF5B", x"CBFB",
        x"C89B", x"C53A", x"C1FA", x"BEBA", x"BB7A", x"B839", x"B519", x"B1F9",
        x"AED9", x"ABB8", x"A8B8", x"A5B8", x"A2B8", x"9FB7", x"9CD7", x"99F7",
        x"9716", x"9457", x"9175", x"8ED6", x"8C15", x"8975", x"86D5", x"8434",
        x"81B4", x"7F34", x"7CB3", x"7A53", x"77F3", x"7593", x"7332", x"70F2",
        x"6EB1", x"6C92", x"6A51", x"6830", x"6631", x"6410", x"6210", x"600F",
        x"5E30", x"5C2F", x"5A4E", x"588F", x"56AE", x"54EE", x"532E", x"516D",
        x"4FCD", x"4E2D", x"4C8D", x"4AEC", x"496D", x"47CB", x"466C", x"44EC",
        x"436B", x"420B", x"40AB", x"3F4A", x"3E0B", x"3CAA", x"3B6A", x"3A2A",
        x"38E9", x"37CA", x"3689", x"3569", x"3449", x"3328", x"3229", x"3108",
        x"3008", x"2F08", x"2E08", x"2D08", x"2C07", x"2B28", x"2A27", x"2947",
        x"2867", x"2786", x"26C7", x"25E6", x"2527", x"2446", x"2386", x"22C6",
        x"2206", x"2145", x"20A6", x"1FE5", x"1F46", x"1E85", x"1DE5", x"1D45",
        x"1CA5", x"1C05", x"1B65", x"1AC4", x"1A45", x"19A4", x"1924", x"18A5",
        x"1804", x"1784", x"1704", x"1684", x"1603", x"15A4", x"1524", x"14A3",
        x"1447", x"1367", x"1286", x"11C6", x"1106", x"1045", x"0FA6", x"0EE5",
        x"0E45", x"0DA4", x"0D25", x"0C84", x"0C04", x"0B84", x"0B04", x"0A84",
        x"0A03", x"09A3", x"0943", x"08E3", x"0883", x"0823", x"07C3", x"0762",
        x"0723", x"06C2", x"0682", x"0643", x"05E2", x"05A2", x"0561", x"0542",
        x"0502", x"04C2", x"0481", x"0462", x"0421", x"0402", x"03C1", x"03A1",
        x"0381", x"0362", x"0321", x"0301", x"02E1", x"02C1", x"02A1", x"0281",
        x"0260", x"0261", x"0241", x"0221", x"0201", x"01E0", x"01E1", x"01C1",
        x"01A0", x"01A1", x"0180", x"0181", x"0160", x"0161", x"0140", x"0141",
        x"0120", x"0121", x"0100", x"0100", x"0101", x"00E0", x"00E0", x"00E1",
        x"00C0", x"00C0", x"00C1", x"00A0", x"00A0", x"00A0", x"00A1", x"0080",
        x"0080", x"0080", x"0081", x"0060", x"0060", x"0060", x"0060", x"0060",
        x"0061", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040",
        x"0041", x"0020", x"0020", x"0020", x"0020", x"0020", x"0020", x"0020",
        x"0020", x"0020", x"0020", x"0020", x"0021", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000"
        -- ]]]
    );
    -- ... and what the radius' logarithm is above the larger one (11 bits) & its step down (5)
    signal r_co : t_r16 := (
        -- [[[ CO
        x"801F", x"7C1F", x"783E", x"747D", x"70DD", x"6D3D", x"699B", x"663B",
        x"62DA", x"5F9A", x"5C58", x"5959", x"5637", x"5357", x"5076", x"4DB6",
        x"4AF5", x"4854", x"45D4", x"4354", x"40D2", x"3E92", x"3C52", x"3A11",
        x"37F0", x"35F0", x"33F0", x"31EE", x"302F", x"2E4E", x"2C8D", x"2AED",
        x"294D", x"27AC", x"262C", x"24AB", x"234B", x"21EB", x"208A", x"1F4A",
        x"1E09", x"1CE9", x"1BC9", x"1AA8", x"19A8", x"18A8", x"17A8", x"16A7",
        x"15C7", x"14E7", x"1406", x"1346", x"1286", x"11C6", x"1106", x"1045",
        x"0FA5", x"0F05", x"0E65", x"0DC4", x"0D44", x"0CC5", x"0C24", x"0BA3",
        x"0B44", x"0AC4", x"0A43", x"09E3", x"0983", x"0923", x"08C3", x"0863",
        x"0803", x"07A2", x"0763", x"0702", x"06C2", x"0682", x"0643", x"05E2",
        x"05A1", x"0582", x"0542", x"0502", x"04C1", x"04A2", x"0461", x"0442",
        x"0401", x"03E1", x"03C2", x"0381", x"0361", x"0341", x"0321", x"0301",
        x"02E1", x"02C1", x"02A1", x"0281", x"0261", x"0240", x"0241", x"0221",
        x"0200", x"0201", x"01E1", x"01C0", x"01C1", x"01A0", x"01A1", x"0181",
        x"0160", x"0160", x"0161", x"0140", x"0141", x"0120", x"0121", x"0100",
        x"0100", x"0101", x"00E0", x"00E0", x"00E0", x"00E1", x"00C0", x"00C0",
        x"00C1", x"00A0", x"00A1", x"0080", x"0080", x"0081", x"0060", x"0060",
        x"0060", x"0061", x"0040", x"0040", x"0040", x"0040", x"0040", x"0041",
        x"0020", x"0020", x"0020", x"0020", x"0020", x"0020", x"0020", x"0020",
        x"0020", x"0020", x"0020", x"0020", x"0021", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000"
        -- ]]]
    );
    -- the light's direction by the angle round the flower, half a turn: |sin| (7 bits, at bit 8) & |cos| (7 bits)
    signal r_sn : t_r16 := (
        -- [[[ SN
        x"0059", x"0159", x"0258", x"0358", x"0458", x"0558", x"0758", x"0858",
        x"0958", x"0A58", x"0B58", x"0C58", x"0D58", x"0E57", x"0F57", x"1057",
        x"1157", x"1257", x"1356", x"1456", x"1656", x"1756", x"1855", x"1955",
        x"1A55", x"1B54", x"1C54", x"1D54", x"1E53", x"1F53", x"2053", x"2152",
        x"2252", x"2351", x"2451", x"2550", x"2650", x"2750", x"284F", x"294F",
        x"2A4E", x"2B4E", x"2C4D", x"2D4C", x"2E4C", x"2E4B", x"2F4B", x"304A",
        x"314A", x"3249", x"3348", x"3448", x"3547", x"3646", x"3646", x"3745",
        x"3844", x"3944", x"3A43", x"3B42", x"3B42", x"3C41", x"3D40", x"3E3F",
        x"3F3F", x"3F3E", x"403D", x"413C", x"423B", x"423B", x"433A", x"4439",
        x"4438", x"4537", x"4636", x"4636", x"4735", x"4834", x"4833", x"4932",
        x"4A31", x"4A30", x"4B2F", x"4B2E", x"4C2E", x"4C2D", x"4D2C", x"4E2B",
        x"4E2A", x"4F29", x"4F28", x"5027", x"5026", x"5025", x"5124", x"5123",
        x"5222", x"5221", x"5320", x"531F", x"531E", x"541D", x"541C", x"541B",
        x"551A", x"5519", x"5518", x"5617", x"5616", x"5614", x"5613", x"5712",
        x"5711", x"5710", x"570F", x"570E", x"580D", x"580C", x"580B", x"580A",
        x"5809", x"5808", x"5807", x"5805", x"5804", x"5803", x"5802", x"5901",
        x"5900", x"5901", x"5802", x"5803", x"5804", x"5805", x"5807", x"5808",
        x"5809", x"580A", x"580B", x"580C", x"580D", x"570E", x"570F", x"5710",
        x"5711", x"5712", x"5613", x"5614", x"5616", x"5617", x"5518", x"5519",
        x"551A", x"541B", x"541C", x"541D", x"531E", x"531F", x"5320", x"5221",
        x"5222", x"5123", x"5124", x"5025", x"5026", x"5027", x"4F28", x"4F29",
        x"4E2A", x"4E2B", x"4D2C", x"4C2D", x"4C2E", x"4B2E", x"4B2F", x"4A30",
        x"4A31", x"4932", x"4833", x"4834", x"4735", x"4636", x"4636", x"4537",
        x"4438", x"4439", x"433A", x"423B", x"423B", x"413C", x"403D", x"3F3E",
        x"3F3F", x"3E3F", x"3D40", x"3C41", x"3B42", x"3B42", x"3A43", x"3944",
        x"3844", x"3745", x"3646", x"3646", x"3547", x"3448", x"3348", x"3249",
        x"314A", x"304A", x"2F4B", x"2E4B", x"2E4C", x"2D4C", x"2C4D", x"2B4E",
        x"2A4E", x"294F", x"284F", x"2750", x"2650", x"2550", x"2451", x"2351",
        x"2252", x"2152", x"2053", x"1F53", x"1E53", x"1D54", x"1C54", x"1B54",
        x"1A55", x"1955", x"1855", x"1756", x"1656", x"1456", x"1356", x"1257",
        x"1157", x"1057", x"0F57", x"0E57", x"0D58", x"0C58", x"0B58", x"0A58",
        x"0958", x"0858", x"0758", x"0558", x"0458", x"0358", x"0258", x"0159"
        -- ]]]
    );
    -- the shade under an edge by how near it is (6 bits); the upper half is the ground's
    signal r_oc : t_r16 := (
        -- [[[ OC
        x"004D", x"004D", x"004D", x"004E", x"004F", x"0050", x"0051", x"0053",
        x"0054", x"0056", x"0059", x"005B", x"005D", x"0060", x"0063", x"0066",
        x"0069", x"006C", x"0070", x"0073", x"0077", x"007B", x"007F", x"0083",
        x"0086", x"008B", x"008F", x"0093", x"0097", x"009B", x"009F", x"00A4",
        x"00A8", x"00AC", x"00B0", x"00B5", x"00B9", x"00BD", x"00C1", x"00C5",
        x"00C9", x"00CD", x"00D1", x"00D4", x"00D8", x"00DC", x"00DF", x"00E2",
        x"00E5", x"00E8", x"00EB", x"00EE", x"00F1", x"00F3", x"00F5", x"00F7",
        x"00F9", x"00FA", x"00FC", x"00FD", x"00FE", x"00FE", x"00FF", x"00FF",
        x"008C", x"008C", x"008D", x"008D", x"008E", x"008E", x"008F", x"0090",
        x"0091", x"0093", x"0094", x"0096", x"0097", x"0099", x"009B", x"009D",
        x"009F", x"00A1", x"00A3", x"00A5", x"00A8", x"00AA", x"00AC", x"00AF",
        x"00B2", x"00B4", x"00B7", x"00B9", x"00BC", x"00BF", x"00C2", x"00C4",
        x"00C7", x"00CA", x"00CC", x"00CF", x"00D2", x"00D4", x"00D7", x"00DA",
        x"00DC", x"00DF", x"00E1", x"00E4", x"00E6", x"00E8", x"00EA", x"00ED",
        x"00EF", x"00F1", x"00F2", x"00F4", x"00F6", x"00F7", x"00F9", x"00FA",
        x"00FB", x"00FC", x"00FD", x"00FE", x"00FE", x"00FF", x"00FF", x"00FF",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000"
        -- ]]]
    );
    -- the light on a surface by its tilt to the light
    signal r_lt : t_r16 := (
        -- [[[ LT
        x"0057", x"0058", x"0059", x"005A", x"005C", x"005D", x"005E", x"0060",
        x"0061", x"0062", x"0064", x"0065", x"0066", x"0068", x"0069", x"006A",
        x"006C", x"006D", x"006E", x"0070", x"0071", x"0072", x"0074", x"0075",
        x"0076", x"0078", x"0079", x"007A", x"007B", x"007D", x"007E", x"007F",
        x"0081", x"0082", x"0083", x"0085", x"0086", x"0087", x"0089", x"008A",
        x"008B", x"008D", x"008E", x"008F", x"0091", x"0092", x"0093", x"0095",
        x"0096", x"0097", x"0099", x"009A", x"009B", x"009C", x"009E", x"009F",
        x"00A0", x"00A2", x"00A3", x"00A4", x"00A6", x"00A7", x"00A8", x"00AA",
        x"00AB", x"00AC", x"00AE", x"00AF", x"00B0", x"00B2", x"00B3", x"00B4",
        x"00B6", x"00B7", x"00B8", x"00BA", x"00BB", x"00BC", x"00BD", x"00BF",
        x"00C0", x"00C1", x"00C3", x"00C4", x"00C5", x"00C7", x"00C8", x"00C9",
        x"00CB", x"00CC", x"00CD", x"00CF", x"00D0", x"00D1", x"00D3", x"00D4",
        x"00D5", x"00D7", x"00D8", x"00D9", x"00DB", x"00DC", x"00DD", x"00DE",
        x"00E0", x"00E1", x"00E2", x"00E4", x"00E5", x"00E6", x"00E8", x"00E9",
        x"00EA", x"00EC", x"00ED", x"00EE", x"00F0", x"00F1", x"00F2", x"00F4",
        x"00F5", x"00F6", x"00F8", x"00F9", x"00FA", x"00FC", x"00FD", x"00FE",
        x"0100", x"0101", x"0102", x"0103", x"0105", x"0106", x"0107", x"0109",
        x"010A", x"010D", x"0111", x"0114", x"0117", x"011B", x"011E", x"0121",
        x"0125", x"0128", x"012B", x"012F", x"0132", x"0135", x"0139", x"013C",
        x"013F", x"0143", x"0146", x"0149", x"014C", x"0150", x"0153", x"0156",
        x"015A", x"015C", x"015E", x"0160", x"0162", x"0164", x"0166", x"0168",
        x"016A", x"016C", x"016E", x"0170", x"0172", x"0174", x"0176", x"0178",
        x"017A", x"017C", x"017E", x"0180", x"0182", x"0184", x"0186", x"0188",
        x"018A", x"018C", x"018E", x"0190", x"0192", x"0194", x"0196", x"0198",
        x"019A", x"019C", x"019E", x"01A0", x"01A2", x"01A4", x"01A6", x"01A8",
        x"01A8", x"01A8", x"01A8", x"01A8", x"01A8", x"01A8", x"01A8", x"01A8",
        x"01A8", x"01A8", x"01A8", x"01A8", x"01A8", x"01A8", x"01A8", x"01A8",
        x"01A8", x"01A8", x"01A8", x"01A8", x"01A8", x"01A8", x"01A8", x"01A8",
        x"01A8", x"01A8", x"01A8", x"01A8", x"01A8", x"01A8", x"01A8", x"01A8",
        x"01A8", x"01A8", x"01A8", x"01A8", x"01A8", x"01A8", x"01A8", x"01A8",
        x"01A8", x"01A8", x"01A8", x"01A8", x"01A8", x"01A8", x"01A8", x"01A8",
        x"01A8", x"01A8", x"01A8", x"01A8", x"01A8", x"01A8", x"01A8", x"01A8"
        -- ]]]
    );
    -- the outlines: bank & (0 petals, 1 florets) & point; row A / B; depth, step, slant & tilt & seam (or the room beside)
    signal r_ua0 : t_r16 := (
        -- [[[ UA0
        x"0199", x"0173", x"0150", x"012F", x"0113", x"00F8", x"00DF", x"00C8",
        x"00B4", x"00A1", x"008F", x"007F", x"0070", x"0063", x"0056", x"004B",
        x"0041", x"0038", x"002F", x"0028", x"0021", x"001B", x"0016", x"0011",
        x"000D", x"000A", x"0007", x"0004", x"0003", x"0001", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0001", x"0003", x"0004", x"0007", x"000A",
        x"000D", x"0011", x"0016", x"001B", x"0021", x"0028", x"002F", x"0038",
        x"0041", x"004B", x"0056", x"0063", x"0070", x"007F", x"008F", x"00A1",
        x"00B4", x"00C8", x"00DF", x"00F8", x"0113", x"012F", x"0150", x"0173",
        x"0217", x"01BF", x"0187", x"015C", x"0138", x"0119", x"00FD", x"00E4",
        x"00CE", x"00B9", x"00A7", x"0095", x"0086", x"0077", x"006A", x"005D",
        x"0052", x"0047", x"003D", x"0035", x"002D", x"0025", x"001F", x"0019",
        x"0013", x"000F", x"000B", x"0008", x"0005", x"0003", x"0001", x"0000",
        x"0000", x"0000", x"0001", x"0003", x"0005", x"0008", x"000B", x"000F",
        x"0013", x"0019", x"001F", x"0025", x"002D", x"0035", x"003D", x"0047",
        x"0052", x"005D", x"006A", x"0077", x"0086", x"0095", x"00A7", x"00B9",
        x"00CE", x"00E4", x"00FD", x"0119", x"0138", x"015C", x"0187", x"01BF",
        x"0199", x"0173", x"0150", x"012F", x"0113", x"00F8", x"00DF", x"00C8",
        x"00B4", x"00A1", x"008F", x"007F", x"0070", x"0063", x"0056", x"004B",
        x"0041", x"0038", x"002F", x"0028", x"0021", x"001B", x"0016", x"0011",
        x"000D", x"000A", x"0007", x"0004", x"0003", x"0001", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0001", x"0003", x"0004", x"0007", x"000A",
        x"000D", x"0011", x"0016", x"001B", x"0021", x"0028", x"002F", x"0038",
        x"0041", x"004B", x"0056", x"0063", x"0070", x"007F", x"008F", x"00A1",
        x"00B4", x"00C8", x"00DF", x"00F8", x"0113", x"012F", x"0150", x"0173",
        x"0217", x"01BF", x"0187", x"015C", x"0138", x"0119", x"00FD", x"00E4",
        x"00CE", x"00B9", x"00A7", x"0095", x"0086", x"0077", x"006A", x"005D",
        x"0052", x"0047", x"003D", x"0035", x"002D", x"0025", x"001F", x"0019",
        x"0013", x"000F", x"000B", x"0008", x"0005", x"0003", x"0001", x"0000",
        x"0000", x"0000", x"0001", x"0003", x"0005", x"0008", x"000B", x"000F",
        x"0013", x"0019", x"001F", x"0025", x"002D", x"0035", x"003D", x"0047",
        x"0052", x"005D", x"006A", x"0077", x"0086", x"0095", x"00A7", x"00B9",
        x"00CE", x"00E4", x"00FD", x"0119", x"0138", x"015C", x"0187", x"01BF"
        -- ]]]
    );
    signal r_ua1 : t_r16 := (
        -- [[[ UA1
        x"FFDA", x"FFDD", x"FFDF", x"FFE4", x"FFE5", x"FFE7", x"FFE9", x"FFEC",
        x"FFED", x"FFEE", x"FFF0", x"FFF1", x"FFF3", x"FFF3", x"FFF5", x"FFF6",
        x"FFF7", x"FFF7", x"FFF9", x"FFF9", x"FFFA", x"FFFB", x"FFFB", x"FFFC",
        x"FFFD", x"FFFD", x"FFFD", x"FFFF", x"FFFE", x"FFFF", x"0000", x"0000",
        x"0000", x"0000", x"0001", x"0002", x"0001", x"0003", x"0003", x"0003",
        x"0004", x"0005", x"0005", x"0006", x"0007", x"0007", x"0009", x"0009",
        x"000A", x"000B", x"000D", x"000D", x"000F", x"0010", x"0012", x"0013",
        x"0014", x"0017", x"0019", x"001B", x"001C", x"0021", x"0023", x"0026",
        x"FFA8", x"FFC8", x"FFD5", x"FFDC", x"FFE1", x"FFE4", x"FFE7", x"FFEA",
        x"FFEB", x"FFEE", x"FFEE", x"FFF1", x"FFF1", x"FFF3", x"FFF3", x"FFF5",
        x"FFF5", x"FFF6", x"FFF8", x"FFF8", x"FFF8", x"FFFA", x"FFFA", x"FFFA",
        x"FFFC", x"FFFC", x"FFFD", x"FFFD", x"FFFE", x"FFFE", x"FFFF", x"0000",
        x"0000", x"0001", x"0002", x"0002", x"0003", x"0003", x"0004", x"0004",
        x"0006", x"0006", x"0006", x"0008", x"0008", x"0008", x"000A", x"000B",
        x"000B", x"000D", x"000D", x"000F", x"000F", x"0012", x"0012", x"0015",
        x"0016", x"0019", x"001C", x"001F", x"0024", x"002B", x"0038", x"0058",
        x"FFDA", x"FFDD", x"FFDF", x"FFE4", x"FFE5", x"FFE7", x"FFE9", x"FFEC",
        x"FFED", x"FFEE", x"FFF0", x"FFF1", x"FFF3", x"FFF3", x"FFF5", x"FFF6",
        x"FFF7", x"FFF7", x"FFF9", x"FFF9", x"FFFA", x"FFFB", x"FFFB", x"FFFC",
        x"FFFD", x"FFFD", x"FFFD", x"FFFF", x"FFFE", x"FFFF", x"0000", x"0000",
        x"0000", x"0000", x"0001", x"0002", x"0001", x"0003", x"0003", x"0003",
        x"0004", x"0005", x"0005", x"0006", x"0007", x"0007", x"0009", x"0009",
        x"000A", x"000B", x"000D", x"000D", x"000F", x"0010", x"0012", x"0013",
        x"0014", x"0017", x"0019", x"001B", x"001C", x"0021", x"0023", x"0026",
        x"FFA8", x"FFC8", x"FFD5", x"FFDC", x"FFE1", x"FFE4", x"FFE7", x"FFEA",
        x"FFEB", x"FFEE", x"FFEE", x"FFF1", x"FFF1", x"FFF3", x"FFF3", x"FFF5",
        x"FFF5", x"FFF6", x"FFF8", x"FFF8", x"FFF8", x"FFFA", x"FFFA", x"FFFA",
        x"FFFC", x"FFFC", x"FFFD", x"FFFD", x"FFFE", x"FFFE", x"FFFF", x"0000",
        x"0000", x"0001", x"0002", x"0002", x"0003", x"0003", x"0004", x"0004",
        x"0006", x"0006", x"0006", x"0008", x"0008", x"0008", x"000A", x"000B",
        x"000B", x"000D", x"000D", x"000F", x"000F", x"0012", x"0012", x"0015",
        x"0016", x"0019", x"001C", x"001F", x"0024", x"002B", x"0038", x"0058"
        -- ]]]
    );
    signal r_ua2 : t_r16 := (
        -- [[[ UA2
        x"01B4", x"01B6", x"0198", x"019B", x"019D", x"017F", x"017F", x"017F",
        x"015F", x"015F", x"015F", x"013F", x"013F", x"013F", x"011F", x"011F",
        x"011F", x"00FF", x"00FF", x"00FF", x"00DF", x"00DF", x"00DF", x"00BF",
        x"00BF", x"00BF", x"009F", x"009F", x"009F", x"005F", x"003F", x"001F",
        x"001F", x"001F", x"07FF", x"07DF", x"079F", x"079F", x"079F", x"077F",
        x"077F", x"077F", x"075F", x"075F", x"075F", x"073F", x"073F", x"073F",
        x"071F", x"071F", x"071F", x"06FF", x"06FF", x"06FF", x"06DF", x"06DF",
        x"06DF", x"06BF", x"06BF", x"06BF", x"069F", x"069F", x"069F", x"067F",
        x"849F", x"64BF", x"4CDF", x"44FF", x"3D1F", x"351F", x"2D3F", x"2D5F",
        x"257F", x"259F", x"1DBF", x"1DDF", x"15FF", x"15FF", x"161F", x"163F",
        x"0E5F", x"0E7F", x"0E9F", x"0EBF", x"0EDF", x"0EDF", x"06FF", x"071F",
        x"073F", x"075F", x"077F", x"079F", x"07BF", x"07BF", x"07DF", x"07FF",
        x"001F", x"003F", x"005F", x"007F", x"007F", x"009F", x"00BF", x"00DF",
        x"00FF", x"011F", x"093F", x"095F", x"095F", x"097F", x"099F", x"09BF",
        x"11DF", x"11FF", x"121F", x"123F", x"1A3F", x"1A5F", x"227F", x"229F",
        x"2ABF", x"2ADF", x"32FF", x"3B1F", x"431F", x"4B3F", x"635F", x"837F",
        x"01B4", x"01B6", x"0198", x"019B", x"019D", x"017F", x"017F", x"017F",
        x"015F", x"015F", x"015F", x"013F", x"013F", x"013F", x"011F", x"011F",
        x"011F", x"00FF", x"00FF", x"00FF", x"00DF", x"00DF", x"00DF", x"00BF",
        x"00BF", x"00BF", x"009F", x"009F", x"009F", x"005F", x"003F", x"001F",
        x"001F", x"001F", x"07FF", x"07DF", x"079F", x"079F", x"079F", x"077F",
        x"077F", x"077F", x"075F", x"075F", x"075F", x"073F", x"073F", x"073F",
        x"071F", x"071F", x"071F", x"06FF", x"06FF", x"06FF", x"06DF", x"06DF",
        x"06DF", x"06BF", x"06BF", x"06BF", x"069F", x"069F", x"069F", x"067F",
        x"849F", x"64BF", x"4CDF", x"44FF", x"3D1F", x"351F", x"2D3F", x"2D5F",
        x"257F", x"259F", x"1DBF", x"1DDF", x"15FF", x"15FF", x"161F", x"163F",
        x"0E5F", x"0E7F", x"0E9F", x"0EBF", x"0EDF", x"0EDF", x"06FF", x"071F",
        x"073F", x"075F", x"077F", x"079F", x"07BF", x"07BF", x"07DF", x"07FF",
        x"001F", x"003F", x"005F", x"007F", x"007F", x"009F", x"00BF", x"00DF",
        x"00FF", x"011F", x"093F", x"095F", x"095F", x"097F", x"099F", x"09BF",
        x"11DF", x"11FF", x"121F", x"123F", x"1A3F", x"1A5F", x"227F", x"229F",
        x"2ABF", x"2ADF", x"32FF", x"3B1F", x"431F", x"4B3F", x"635F", x"837F"
        -- ]]]
    );
    signal r_ub0 : t_r16 := (
        -- [[[ UB0
        x"01BD", x"0195", x"0170", x"014E", x"0130", x"0114", x"00F9", x"00E1",
        x"00CB", x"00B6", x"00A3", x"0091", x"0081", x"0072", x"0064", x"0058",
        x"004C", x"0042", x"0038", x"002F", x"0028", x"0021", x"001A", x"0015",
        x"0010", x"000C", x"0009", x"0006", x"0003", x"0002", x"0001", x"0000",
        x"0000", x"0000", x"0001", x"0002", x"0003", x"0006", x"0009", x"000C",
        x"0010", x"0015", x"001A", x"0021", x"0028", x"002F", x"0038", x"0042",
        x"004C", x"0058", x"0064", x"0072", x"0081", x"0091", x"00A3", x"00B6",
        x"00CB", x"00E1", x"00F9", x"0114", x"0130", x"014E", x"0170", x"0195",
        x"0217", x"01BF", x"0187", x"015C", x"0138", x"0119", x"00FD", x"00E4",
        x"00CE", x"00B9", x"00A7", x"0095", x"0086", x"0077", x"006A", x"005D",
        x"0052", x"0047", x"003D", x"0035", x"002D", x"0025", x"001F", x"0019",
        x"0013", x"000F", x"000B", x"0008", x"0005", x"0003", x"0001", x"0000",
        x"0000", x"0000", x"0001", x"0003", x"0005", x"0008", x"000B", x"000F",
        x"0013", x"0019", x"001F", x"0025", x"002D", x"0035", x"003D", x"0047",
        x"0052", x"005D", x"006A", x"0077", x"0086", x"0095", x"00A7", x"00B9",
        x"00CE", x"00E4", x"00FD", x"0119", x"0138", x"015C", x"0187", x"01BF",
        x"01BD", x"0195", x"0170", x"014E", x"0130", x"0114", x"00F9", x"00E1",
        x"00CB", x"00B6", x"00A3", x"0091", x"0081", x"0072", x"0064", x"0058",
        x"004C", x"0042", x"0038", x"002F", x"0028", x"0021", x"001A", x"0015",
        x"0010", x"000C", x"0009", x"0006", x"0003", x"0002", x"0001", x"0000",
        x"0000", x"0000", x"0001", x"0002", x"0003", x"0006", x"0009", x"000C",
        x"0010", x"0015", x"001A", x"0021", x"0028", x"002F", x"0038", x"0042",
        x"004C", x"0058", x"0064", x"0072", x"0081", x"0091", x"00A3", x"00B6",
        x"00CB", x"00E1", x"00F9", x"0114", x"0130", x"014E", x"0170", x"0195",
        x"0217", x"01BF", x"0187", x"015C", x"0138", x"0119", x"00FD", x"00E4",
        x"00CE", x"00B9", x"00A7", x"0095", x"0086", x"0077", x"006A", x"005D",
        x"0052", x"0047", x"003D", x"0035", x"002D", x"0025", x"001F", x"0019",
        x"0013", x"000F", x"000B", x"0008", x"0005", x"0003", x"0001", x"0000",
        x"0000", x"0000", x"0001", x"0003", x"0005", x"0008", x"000B", x"000F",
        x"0013", x"0019", x"001F", x"0025", x"002D", x"0035", x"003D", x"0047",
        x"0052", x"005D", x"006A", x"0077", x"0086", x"0095", x"00A7", x"00B9",
        x"00CE", x"00E4", x"00FD", x"0119", x"0138", x"015C", x"0187", x"01BF"
        -- ]]]
    );
    signal r_ub1 : t_r16 := (
        -- [[[ UB1
        x"FFD8", x"FFDB", x"FFDE", x"FFE2", x"FFE4", x"FFE5", x"FFE8", x"FFEA",
        x"FFEB", x"FFED", x"FFEE", x"FFF0", x"FFF1", x"FFF2", x"FFF4", x"FFF4",
        x"FFF6", x"FFF6", x"FFF7", x"FFF9", x"FFF9", x"FFF9", x"FFFB", x"FFFB",
        x"FFFC", x"FFFD", x"FFFD", x"FFFD", x"FFFF", x"FFFF", x"FFFF", x"0000",
        x"0000", x"0001", x"0001", x"0001", x"0003", x"0003", x"0003", x"0004",
        x"0005", x"0005", x"0007", x"0007", x"0007", x"0009", x"000A", x"000A",
        x"000C", x"000C", x"000E", x"000F", x"0010", x"0012", x"0013", x"0015",
        x"0016", x"0018", x"001B", x"001C", x"001E", x"0022", x"0025", x"0028",
        x"FFA8", x"FFC8", x"FFD5", x"FFDC", x"FFE1", x"FFE4", x"FFE7", x"FFEA",
        x"FFEB", x"FFEE", x"FFEE", x"FFF1", x"FFF1", x"FFF3", x"FFF3", x"FFF5",
        x"FFF5", x"FFF6", x"FFF8", x"FFF8", x"FFF8", x"FFFA", x"FFFA", x"FFFA",
        x"FFFC", x"FFFC", x"FFFD", x"FFFD", x"FFFE", x"FFFE", x"FFFF", x"0000",
        x"0000", x"0001", x"0002", x"0002", x"0003", x"0003", x"0004", x"0004",
        x"0006", x"0006", x"0006", x"0008", x"0008", x"0008", x"000A", x"000B",
        x"000B", x"000D", x"000D", x"000F", x"000F", x"0012", x"0012", x"0015",
        x"0016", x"0019", x"001C", x"001F", x"0024", x"002B", x"0038", x"0058",
        x"FFD8", x"FFDB", x"FFDE", x"FFE2", x"FFE4", x"FFE5", x"FFE8", x"FFEA",
        x"FFEB", x"FFED", x"FFEE", x"FFF0", x"FFF1", x"FFF2", x"FFF4", x"FFF4",
        x"FFF6", x"FFF6", x"FFF7", x"FFF9", x"FFF9", x"FFF9", x"FFFB", x"FFFB",
        x"FFFC", x"FFFD", x"FFFD", x"FFFD", x"FFFF", x"FFFF", x"FFFF", x"0000",
        x"0000", x"0001", x"0001", x"0001", x"0003", x"0003", x"0003", x"0004",
        x"0005", x"0005", x"0007", x"0007", x"0007", x"0009", x"000A", x"000A",
        x"000C", x"000C", x"000E", x"000F", x"0010", x"0012", x"0013", x"0015",
        x"0016", x"0018", x"001B", x"001C", x"001E", x"0022", x"0025", x"0028",
        x"FFA8", x"FFC8", x"FFD5", x"FFDC", x"FFE1", x"FFE4", x"FFE7", x"FFEA",
        x"FFEB", x"FFEE", x"FFEE", x"FFF1", x"FFF1", x"FFF3", x"FFF3", x"FFF5",
        x"FFF5", x"FFF6", x"FFF8", x"FFF8", x"FFF8", x"FFFA", x"FFFA", x"FFFA",
        x"FFFC", x"FFFC", x"FFFD", x"FFFD", x"FFFE", x"FFFE", x"FFFF", x"0000",
        x"0000", x"0001", x"0002", x"0002", x"0003", x"0003", x"0004", x"0004",
        x"0006", x"0006", x"0006", x"0008", x"0008", x"0008", x"000A", x"000B",
        x"000B", x"000D", x"000D", x"000F", x"000F", x"0012", x"0012", x"0015",
        x"0016", x"0019", x"001C", x"001F", x"0024", x"002B", x"0038", x"0058"
        -- ]]]
    );
    signal r_ub2 : t_r16 := (
        -- [[[ UB2
        x"01B4", x"01B6", x"0198", x"019B", x"019D", x"017F", x"017F", x"017F",
        x"015F", x"015F", x"015F", x"013F", x"013F", x"013F", x"011F", x"011F",
        x"011F", x"00FF", x"00FF", x"00FF", x"00DF", x"00DF", x"00DF", x"00BF",
        x"00BF", x"00BF", x"009F", x"009F", x"009F", x"005F", x"003F", x"001F",
        x"001F", x"001F", x"07FF", x"07DF", x"079F", x"079F", x"079F", x"077F",
        x"077F", x"077F", x"075F", x"075F", x"075F", x"073F", x"073F", x"073F",
        x"071F", x"071F", x"071F", x"06FF", x"06FF", x"06FF", x"06DF", x"06DF",
        x"06DF", x"06BF", x"06BF", x"06BF", x"069F", x"069F", x"069F", x"067F",
        x"849F", x"64BF", x"4CDF", x"44FF", x"3D1F", x"351F", x"2D3F", x"2D5F",
        x"257F", x"259F", x"1DBF", x"1DDF", x"15FF", x"15FF", x"161F", x"163F",
        x"0E5F", x"0E7F", x"0E9F", x"0EBF", x"0EDF", x"0EDF", x"06FF", x"071F",
        x"073F", x"075F", x"077F", x"079F", x"07BF", x"07BF", x"07DF", x"07FF",
        x"001F", x"003F", x"005F", x"007F", x"007F", x"009F", x"00BF", x"00DF",
        x"00FF", x"011F", x"093F", x"095F", x"095F", x"097F", x"099F", x"09BF",
        x"11DF", x"11FF", x"121F", x"123F", x"1A3F", x"1A5F", x"227F", x"229F",
        x"2ABF", x"2ADF", x"32FF", x"3B1F", x"431F", x"4B3F", x"635F", x"837F",
        x"01B4", x"01B6", x"0198", x"019B", x"019D", x"017F", x"017F", x"017F",
        x"015F", x"015F", x"015F", x"013F", x"013F", x"013F", x"011F", x"011F",
        x"011F", x"00FF", x"00FF", x"00FF", x"00DF", x"00DF", x"00DF", x"00BF",
        x"00BF", x"00BF", x"009F", x"009F", x"009F", x"005F", x"003F", x"001F",
        x"001F", x"001F", x"07FF", x"07DF", x"079F", x"079F", x"079F", x"077F",
        x"077F", x"077F", x"075F", x"075F", x"075F", x"073F", x"073F", x"073F",
        x"071F", x"071F", x"071F", x"06FF", x"06FF", x"06FF", x"06DF", x"06DF",
        x"06DF", x"06BF", x"06BF", x"06BF", x"069F", x"069F", x"069F", x"067F",
        x"849F", x"64BF", x"4CDF", x"44FF", x"3D1F", x"351F", x"2D3F", x"2D5F",
        x"257F", x"259F", x"1DBF", x"1DDF", x"15FF", x"15FF", x"161F", x"163F",
        x"0E5F", x"0E7F", x"0E9F", x"0EBF", x"0EDF", x"0EDF", x"06FF", x"071F",
        x"073F", x"075F", x"077F", x"079F", x"07BF", x"07BF", x"07DF", x"07FF",
        x"001F", x"003F", x"005F", x"007F", x"007F", x"009F", x"00BF", x"00DF",
        x"00FF", x"011F", x"093F", x"095F", x"095F", x"097F", x"099F", x"09BF",
        x"11DF", x"11FF", x"121F", x"123F", x"1A3F", x"1A5F", x"227F", x"229F",
        x"2ABF", x"2ADF", x"32FF", x"3B1F", x"431F", x"4B3F", x"635F", x"837F"
        -- ]]]
    );
    -- along a petal: bank & place; light (10 bits, at bit 6); Cb (8) & Cr (8)
    signal r_vy : t_r16 := (
        -- [[[ VY
        x"C50D", x"C0C3", x"BC83", x"B443", x"B083", x"A8C3", x"A543", x"9E83",
        x"9B44", x"9544", x"9284", x"8D84", x"8B44", x"8904", x"85C4", x"8484",
        x"8384", x"8385", x"8385", x"8385", x"8385", x"8385", x"8385", x"8385",
        x"8385", x"8385", x"8385", x"8385", x"8385", x"83C4", x"84C4", x"8604",
        x"87C3", x"89C2", x"8C01", x"8EC0", x"91FF", x"94FD", x"987B", x"9BFA",
        x"9FB8", x"A376", x"A734", x"AB32", x"AF30", x"B36E", x"B76C", x"BB29",
        x"BF27", x"C2E5", x"C6A3", x"CA21", x"CD60", x"D05E", x"D31C", x"D59B",
        x"D7DA", x"D9D8", x"DB57", x"DC97", x"DD16", x"DD56", x"DD56", x"DD56",
        x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56",
        x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56",
        x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56",
        x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56",
        x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56",
        x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56",
        x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56",
        x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56",
        x"C50D", x"C0C3", x"BC83", x"B443", x"B083", x"A8C3", x"A543", x"9E83",
        x"9B44", x"9544", x"9284", x"8D84", x"8B44", x"8904", x"85C4", x"8484",
        x"8384", x"8385", x"8385", x"8385", x"8385", x"8385", x"8385", x"8385",
        x"8385", x"8385", x"8385", x"8385", x"8385", x"83C4", x"84C4", x"8604",
        x"87C3", x"89C2", x"8C01", x"8EC0", x"91FF", x"94FD", x"987B", x"9BFA",
        x"9FB8", x"A376", x"A734", x"AB32", x"AF30", x"B36E", x"B76C", x"BB29",
        x"BF27", x"C2E5", x"C6A3", x"CA21", x"CD60", x"D05E", x"D31C", x"D59B",
        x"D7DA", x"D9D8", x"DB57", x"DC97", x"DD16", x"DD56", x"DD56", x"DD56",
        x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56",
        x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56",
        x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56",
        x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56",
        x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56",
        x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56",
        x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56",
        x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56", x"DD56"
        -- ]]]
    );
    signal r_vc : t_r16 := (
        -- [[[ VC
        x"031D", x"031E", x"0320", x"0324", x"0326", x"0329", x"032B", x"042E",
        x"042F", x"0432", x"0433", x"0435", x"0436", x"0437", x"0438", x"0439",
        x"053A", x"053A", x"053A", x"053A", x"053A", x"053A", x"053A", x"053A",
        x"053A", x"053A", x"053A", x"053A", x"0439", x"0439", x"0439", x"0338",
        x"0238", x"0137", x"0036", x"FF34", x"FD33", x"FB32", x"FA30", x"F82E",
        x"F62D", x"F42B", x"F229", x"F027", x"EE26", x"EC24", x"E922", x"E720",
        x"E51E", x"E31D", x"E11B", x"E019", x"DE18", x"DC16", x"DB15", x"DA14",
        x"D813", x"D712", x"D711", x"D611", x"D611", x"D611", x"D611", x"D611",
        x"D611", x"D611", x"D611", x"D611", x"D611", x"D611", x"D611", x"D611",
        x"D611", x"D611", x"D611", x"D611", x"D611", x"D611", x"D611", x"D611",
        x"D611", x"D611", x"D611", x"D611", x"D611", x"D611", x"D611", x"D611",
        x"D611", x"D611", x"D611", x"D611", x"D611", x"D611", x"D611", x"D611",
        x"D611", x"D611", x"D611", x"D611", x"D611", x"D611", x"D611", x"D611",
        x"D611", x"D611", x"D611", x"D611", x"D611", x"D611", x"D611", x"D611",
        x"D611", x"D611", x"D611", x"D611", x"D611", x"D611", x"D611", x"D611",
        x"D611", x"D611", x"D611", x"D611", x"D611", x"D611", x"D611", x"D611",
        x"031D", x"031E", x"0320", x"0324", x"0326", x"0329", x"032B", x"042E",
        x"042F", x"0432", x"0433", x"0435", x"0436", x"0437", x"0438", x"0439",
        x"053A", x"053A", x"053A", x"053A", x"053A", x"053A", x"053A", x"053A",
        x"053A", x"053A", x"053A", x"053A", x"0439", x"0439", x"0439", x"0338",
        x"0238", x"0137", x"0036", x"FF34", x"FD33", x"FB32", x"FA30", x"F82E",
        x"F62D", x"F42B", x"F229", x"F027", x"EE26", x"EC24", x"E922", x"E720",
        x"E51E", x"E31D", x"E11B", x"E019", x"DE18", x"DC16", x"DB15", x"DA14",
        x"D813", x"D712", x"D711", x"D611", x"D611", x"D611", x"D611", x"D611",
        x"D611", x"D611", x"D611", x"D611", x"D611", x"D611", x"D611", x"D611",
        x"D611", x"D611", x"D611", x"D611", x"D611", x"D611", x"D611", x"D611",
        x"D611", x"D611", x"D611", x"D611", x"D611", x"D611", x"D611", x"D611",
        x"D611", x"D611", x"D611", x"D611", x"D611", x"D611", x"D611", x"D611",
        x"D611", x"D611", x"D611", x"D611", x"D611", x"D611", x"D611", x"D611",
        x"D611", x"D611", x"D611", x"D611", x"D611", x"D611", x"D611", x"D611",
        x"D611", x"D611", x"D611", x"D611", x"D611", x"D611", x"D611", x"D611",
        x"D611", x"D611", x"D611", x"D611", x"D611", x"D611", x"D611", x"D611"
        -- ]]]
    );
    -- the processor's table of keys
    signal r_ky : t_m16 := (
        -- [[[ KY
        x"0B33", x"307C", x"2A3D", x"68BC", x"0E66", x"307C", x"2A3D", x"68BC",
        x"0038", x"0003", x"4000", x"4000", x"2000", x"372C", x"3000", x"5C0A",
        x"2000", x"3A2F", x"3000", x"5747", x"0038", x"0004", x"317E", x"2EEF",
        x"2000", x"4A6B", x"4000", x"443C", x"2000", x"520D", x"4000", x"3DE3",
        x"003E", x"0006", x"1B85", x"18F6", x"4000", x"4000", x"4000", x"4F58",
        x"4000", x"4591", x"4000", x"48FF", x"0057", x"0009", x"2000", x"1D71",
        x"499A", x"5436", x"5333", x"3C4D", x"499A", x"5E1E", x"5333", x"35F4",
        x"0063", x"0009", x"12B5", x"10BD", x"2000", x"6AAB", x"6CCD", x"2F9B",
        x"2000", x"7685", x"6CCD", x"2AD8", x"FFC2", x"0005", x"0B4B", x"0A2A",
        x"6000", x"4000", x"399A", x"4F58", x"6000", x"48BA", x"399A", x"45D3",
        x"004A", x"000B", x"238E", x"1F4A", x"7FFF", x"5000", x"6000", x"3F7A",
        x"7333", x"58E4", x"6000", x"3921", x"003E", x"000C", x"1111", x"0F5C",
        x"F6E6", x"0733", x"EF87", x"33D7", x"40A5", x"7330", x"F937", x"007B",
        x"ED6D", x"33D7", x"40A5", x"07B0", x"0000", x"0266", x"EA1B", x"2B33",
        x"4D93", x"2660", x"06E6", x"0400", x"E56D", x"2571", x"5983", x"4000",
        x"0BCB", x"0400", x"E14F", x"228F", x"60F8", x"4000", x"1000", x"0400",
        x"DD6D", x"1FAE", x"69C9", x"4000", x"13CB", x"0400", x"DAD9", x"1CCD",
        x"745D", x"4000", x"178C", x"0400", x"D94F", x"1CCD", x"745D", x"4000",
        x"0315", x"0003", x"001D", x"020E", x"0005", x"003A", x"0376", x"FFD6",
        x"0011", x"02F0", x"FFBA", x"0022", x"01C7", x"FFEC", x"0047", x"012E",
        x"FFF0", x"0047", x"0096", x"FFFC", x"0027", x"02CE", x"FFBE", x"0026",
        x"030D", x"FFC2", x"001E", x"0223", x"FFCF", x"003C", x"0111", x"FFE9",
        x"0044", x"016B", x"FFE2", x"001F", x"0383", x"FFC5", x"0010", x"0335",
        x"FFB4", x"0019", x"0252", x"FFC5", x"0036", x"01EC", x"FFD3", x"0029",
        x"03F9", x"FFFD", x"0001", x"03DF", x"FFF7", x"0001", x"0367", x"FFD0",
        x"FFFE", x"0313", x"FFB7", x"001E", x"0316", x"0017", x"FFF0", x"01E1",
        x"0031", x"FFE8", x"02BC", x"0020", x"0006", x"0340", x"FFB8", x"0018",
        x"0261", x"0029", x"0011", x"0160", x"0033", x"001E", x"03CA", x"FFE7",
        x"0007", x"0313", x"FFB7", x"001E", x"02C9", x"0017", x"0027", x"01A9",
        x"0029", x"003E", x"00A3", x"001E", x"001A", x"02F0", x"FFBA", x"0022",
        x"0315", x"0003", x"001D", x"020E", x"0005", x"003A", x"0376", x"FFD6",
        x"0011", x"02F0", x"FFBA", x"0022", x"0000", x"0000", x"0001", x"0005",
        x"000D", x"001B", x"0030", x"004F", x"007A", x"00B2", x"00FA", x"0154",
        x"01C3", x"0249", x"02E9", x"03A7", x"0487", x"058B", x"06BA", x"0818",
        x"09AB", x"0B7C", x"0D94", x"0FFE", x"12CA", x"160C", x"19E0", x"1E70",
        x"23FC", x"2AF6", x"3440", x"4256", x"0000", x"0010", x"0040", x"0090",
        x"0101", x"0192", x"0245", x"031A", x"0410", x"052B", x"0669", x"07CD",
        x"0957", x"0B0A", x"0CE6", x"0EEF", x"1126", x"138E", x"162B", x"1901",
        x"1C14", x"1F6B", x"230C", x"2701", x"2B56", x"3019", x"3561", x"3B4C",
        x"4208", x"49E3", x"5375", x"6040", x"0000", x"01B7", x"0381", x"055E",
        x"074D", x"0950", x"0B65", x"0D8F", x"0FCC", x"121E", x"1484", x"1701",
        x"1994", x"1C3E", x"1F00", x"21DC", x"24D3", x"27E7", x"2B19", x"2E6C",
        x"31E3", x"3580", x"3949", x"3D43", x"4174", x"45E5", x"4AA4", x"4FC0",
        x"5556", x"5B93", x"62CD", x"6BE7", x"0000", x"0308", x"0620", x"0948",
        x"0C80", x"0FC8", x"1320", x"1688", x"1A00", x"1D88", x"2120", x"24C8",
        x"2880", x"2C48", x"3020", x"3408", x"3800", x"3C08", x"401F", x"4447",
        x"487F", x"4CC7", x"511F", x"5587", x"59FF", x"5E87", x"631F", x"67C7",
        x"6C7F", x"7147", x"761F", x"7B07", x"0000", x"0EEE", x"16F1", x"1D80",
        x"2343", x"287E", x"2D56", x"31E2", x"3631", x"3A4C", x"3E3B", x"4205",
        x"45AE", x"4939", x"4CAB", x"5004", x"5349", x"5679", x"5998", x"5CA6",
        x"5FA4", x"6294", x"6576", x"684C", x"6B16", x"6DD5", x"7089", x"7333",
        x"75D3", x"786B", x"7AFA", x"7D80", x"7FFF", x"7785", x"6F3E", x"672A",
        x"5F4A", x"57A1", x"502F", x"48F7", x"41F9", x"3B39", x"34B8", x"2E79",
        x"287E", x"22CC", x"1D65", x"184E", x"138C", x"0F26", x"0B25", x"0792",
        x"047D", x"0200", x"004E", x"0000", x"0000", x"0000", x"0001", x"0002",
        x"0004", x"0005", x"0006", x"0007", x"0008", x"0009", x"000A", x"000B",
        x"000C", x"000C", x"000D", x"000E", x"000E", x"000F", x"000F", x"0010",
        x"0010", x"0011", x"0011", x"0012", x"0012", x"0013", x"0013", x"0013",
        x"0014", x"0014", x"0014", x"0015", x"0015", x"0015", x"0016", x"0016",
        x"0016", x"0017", x"0017", x"0017", x"0017", x"0018", x"0018", x"0018",
        x"0018", x"0018", x"0019", x"0019", x"0019", x"0019", x"001A", x"001A",
        x"001A", x"001A", x"001A", x"001A", x"001B", x"001B", x"001B", x"001B",
        x"001B", x"001C", x"001C", x"001C", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000"
        -- ]]]
    );
    -- its program
    signal r_pm : t_pm := (
        -- [[[ PM
        x"0037", x"3001", x"D00C", x"000D", x"8038", x"8310", x"0D40", x"8308",
        x"0038", x"3001", x"E004", x"8304", x"0006", x"8039", x"8310", x"0E00",
        x"3C88", x"3014", x"E015", x"1015", x"E017", x"0E00", x"8C88", x"0037",
        x"3001", x"D021", x"020B", x"E021", x"0C88", x"3C90", x"5006", x"1C90",
        x"C022", x"0C88", x"8C90", x"1C90", x"4C98", x"8CA0", x"0206", x"5002",
        x"E02A", x"3033", x"8CA8", x"0039", x"3001", x"E00D", x"0088", x"1088",
        x"303D", x"803A", x"0037", x"3001", x"D03A", x"020B", x"E03A", x"003A",
        x"5006", x"803A", x"003A", x"103D", x"803D", x"020A", x"E044", x"0209",
        x"4034", x"0206", x"1041", x"8041", x"00A2", x"8310", x"003D", x"1041",
        x"1C80", x"8146", x"0097", x"3030", x"E05F", x"0097", x"6025", x"102F",
        x"8140", x"0097", x"5004", x"803A", x"5004", x"103A", x"803A", x"0097",
        x"500C", x"103A", x"1097", x"803A", x"0032", x"303A", x"C063", x"6029",
        x"1031", x"8140", x"0000", x"8042", x"6042", x"8043", x"00A1", x"8310",
        x"0CB0", x"8044", x"0008", x"8045", x"00A9", x"8046", x"0007", x"8047",
        x"0000", x"8048", x"8049", x"C08D", x"00A4", x"8310", x"0CB8", x"8044",
        x"0005", x"8045", x"00AC", x"8046", x"0004", x"8047", x"0001", x"8049",
        x"C08D", x"00A3", x"8310", x"0CC0", x"8044", x"0008", x"8045", x"00AB",
        x"8046", x"0007", x"8047", x"0002", x"8049", x"0044", x"8310", x"020D",
        x"804A", x"0044", x"1045", x"8310", x"020D", x"304A", x"804B", x"0046",
        x"604B", x"104A", x"804C", x"0048", x"8310", x"004C", x"8D20", x"0048",
        x"1001", x"8048", x"0044", x"1001", x"8044", x"0047", x"3001", x"8047",
        x"E08D", x"0049", x"3001", x"D074", x"3001", x"D081", x"0042", x"601E",
        x"112C", x"804D", x"1026", x"80C8", x"0028", x"304D", x"80C9", x"004D",
        x"3021", x"E0BB", x"0000", x"803A", x"3024", x"D0C0", x"0024", x"803A",
        x"003A", x"602E", x"1023", x"804E", x"304D", x"3026", x"80CA", x"0000",
        x"304D", x"301C", x"80CB", x"002B", x"304E", x"104D", x"80CC", x"00A2",
        x"8310", x"0C7C", x"104E", x"80CD", x"0004", x"804F", x"8310", x"0CC8",
        x"102D", x"E0DB", x"0000", x"803A", x"3032", x"D0E0", x"0032", x"803A",
        x"003A", x"4010", x"8050", x"0206", x"5002", x"E0E7", x"3033", x"803A",
        x"103A", x"4009", x"8310", x"0206", x"5002", x"E0EF", x"3033", x"6CF0",
        x"1CE0", x"803A", x"0050", x"8310", x"003A", x"6D00", x"803A", x"004F",
        x"8310", x"003A", x"8CD0", x"004F", x"3001", x"E0D5", x"00D0", x"8142",
        x"00D2", x"3017", x"D104", x"0000", x"1017", x"814A", x"00D3", x"3017",
        x"D10A", x"0000", x"1017", x"814B", x"00D4", x"301A", x"E110", x"0000",
        x"101A", x"803F", x"00D0", x"10D0", x"803A", x"103A", x"402A", x"8051",
        x"8156", x"0140", x"3031", x"5002", x"1031", x"112E", x"803A", x"0043",
        x"6022", x"803B", x"003A", x"303B", x"803A", x"020C", x"E12A", x"003A",
        x"1020", x"803A", x"003A", x"302B", x"E12E", x"0000", x"102B", x"8141",
        x"0000", x"304D", x"301D", x"8155", x"012D", x"8148", x"00D1", x"10D1",
        x"803A", x"103A", x"803A", x"103A", x"30D1", x"8052", x"00A2", x"8144",
        x"8310", x"0C74", x"8053", x"00AA", x"5006", x"803A", x"002D", x"303A",
        x"8147", x"00AA", x"5004", x"8054", x"00AA", x"600B", x"803A", x"0013",
        x"303A", x"8055", x"008D", x"108D", x"303E", x"803A", x"0037", x"3001",
        x"D15E", x"020B", x"E15E", x"003A", x"5006", x"803A", x"003A", x"103E",
        x"803E", x"020F", x"D16A", x"0040", x"814F", x"0095", x"1018", x"5012",
        x"8150", x"C16F", x"003E", x"1040", x"814F", x"0000", x"8150", x"020E",
        x"501E", x"8154", x"013B", x"8151", x"013C", x"8152", x"013D", x"8153",
        x"013B", x"113B", x"113B", x"113B", x"113B", x"5006", x"8159", x"013C",
        x"113C", x"113C", x"113C", x"113C", x"5002", x"815A", x"013D", x"113D",
        x"113D", x"113D", x"113D", x"5002", x"815B", x"0132", x"3135", x"8070",
        x"0133", x"3136", x"8071", x"0134", x"3137", x"8072", x"00AA", x"5002",
        x"803A", x"0032", x"303A", x"805F", x"00A2", x"8310", x"00D1", x"5002",
        x"803A", x"5004", x"103A", x"6C78", x"605F", x"603F", x"301B", x"D1A9",
        x"0000", x"101B", x"4010", x"0206", x"805F", x"012A", x"605F", x"3017",
        x"D1B2", x"0000", x"1017", x"8157", x"012B", x"605F", x"3017", x"D1B9",
        x"0000", x"1017", x"8158", x"0129", x"400E", x"0206", x"8060", x"0000",
        x"8056", x"8057", x"8310", x"0D20", x"803A", x"103A", x"4003", x"8310",
        x"0C84", x"8044", x"0206", x"5002", x"E1CE", x"3033", x"8058", x"0032",
        x"8059", x"000F", x"805A", x"1044", x"8310", x"020D", x"804A", x"005A",
        x"1044", x"1010", x"8310", x"020D", x"304A", x"804B", x"0058", x"604B",
        x"104A", x"804C", x"005A", x"8310", x"0059", x"304C", x"8D80", x"004C",
        x"8D60", x"8059", x"005A", x"3001", x"E1D2", x"0057", x"8310", x"00AA",
        x"6D21", x"1D21", x"5002", x"805B", x"00D0", x"10D0", x"803A", x"103A",
        x"4D22", x"803A", x"302D", x"D1FE", x"0032", x"C200", x"003A", x"103A",
        x"805C", x"1051", x"803A", x"3032", x"D207", x"0032", x"803A", x"003A",
        x"805D", x"00AA", x"5002", x"803A", x"0032", x"303A", x"803A", x"0D23",
        x"603A", x"803A", x"00A2", x"8310", x"003A", x"6C78", x"603F", x"301B",
        x"D21A", x"0000", x"101B", x"4010", x"0206", x"805E", x"002D", x"8061",
        x"E223", x"0000", x"3061", x"302C", x"D226", x"0000", x"102C", x"3054",
        x"8062", x"E22C", x"0000", x"3062", x"803A", x"103A", x"605B", x"8063",
        x"3028", x"E240", x"0063", x"4018", x"8310", x"0206", x"5002", x"E239",
        x"3033", x"6D80", x"1D60", x"803A", x"005C", x"603A", x"8064", x"C242",
        x"005D", x"8064", x"0061", x"302D", x"E2AA", x"0061", x"102D", x"5012",
        x"1056", x"8066", x"8310", x"0064", x"8290", x"0065", x"3064", x"8067",
        x"8288", x"0063", x"3028", x"D260", x"3027", x"D257", x"0000", x"1027",
        x"605E", x"5006", x"301B", x"D25D", x"0000", x"101B", x"8282", x"C2AA",
        x"0067", x"E264", x"0000", x"3067", x"6052", x"301F", x"D268", x"0000",
        x"101F", x"6053", x"3013", x"D26D", x"0000", x"1013", x"1035", x"8310",
        x"020D", x"8281", x"0063", x"6060", x"3129", x"D277", x"0000", x"1129",
        x"803A", x"0063", x"6128", x"103A", x"803A", x"0061", x"D282", x"0062",
        x"D287", x"C284", x"0062", x"E287", x"0000", x"303A", x"803A", x"003A",
        x"300F", x"D28B", x"0000", x"1012", x"E28E", x"0000", x"300F", x"8250",
        x"0061", x"102D", x"5004", x"60D5", x"1011", x"803A", x"0061", x"D29F",
        x"5004", x"60D5", x"1055", x"303A", x"E29F", x"103A", x"803A", x"003A",
        x"3013", x"D2A3", x"0000", x"1013", x"5002", x"803A", x"0066", x"8310",
        x"003A", x"8284", x"0064", x"8065", x"0061", x"3019", x"102D", x"D2B2",
        x"302D", x"C21F", x"0057", x"3001", x"E2B9", x"0014", x"8056", x"0003",
        x"C1C1", x"00D1", x"5004", x"8069", x"0000", x"8068", x"805A", x"0000",
        x"806A", x"0068", x"5010", x"300C", x"E2CA", x"100C", x"1036", x"8310",
        x"020D", x"806A", x"0068", x"312F", x"E2CE", x"0000", x"302C", x"D2D1",
        x"0000", x"102C", x"803A", x"103A", x"803A", x"103A", x"4130", x"803A",
        x"302D", x"D2DC", x"0032", x"C2DE", x"003A", x"103A", x"806B", x"606B",
        x"803A", x"606B", x"803B", x"003A", x"303B", x"803B", x"103B", x"103A",
        x"3032", x"D2EB", x"0000", x"1032", x"806C", x"006A", x"6070", x"1135",
        x"803C", x"0138", x"303C", x"803B", x"006C", x"603B", x"103C", x"806D",
        x"006A", x"6071", x"1136", x"803C", x"0139", x"303C", x"803B", x"006C",
        x"603B", x"103C", x"806E", x"006A", x"6072", x"1137", x"803C", x"013A",
        x"303C", x"803B", x"006C", x"603B", x"103C", x"806F", x"005A", x"8310",
        x"006D", x"8248", x"006E", x"8250", x"006F", x"8244", x"0068", x"1069",
        x"3032", x"D31B", x"0000", x"1032", x"8068", x"005A", x"1001", x"805A",
        x"3016", x"D2BF", x"0001", x"8037", x"8302", x"C325", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000"
        -- ]]]
    );
    -- its numbers
    signal r_pd : t_m16 := (
        -- [[[ PD
        x"0000", x"0001", x"0002", x"0004", x"0005", x"0006", x"0007", x"000B",
        x"000C", x"0010", x"0016", x"0017", x"0018", x"001B", x"0030", x"001F",
        x"0020", x"0028", x"003E", x"003F", x"0040", x"007F", x"0080", x"00FF",
        x"0100", x"0200", x"0202", x"03FF", x"0435", x"043B", x"06E5", x"07FF",
        x"0800", x"0933", x"0C00", x"1179", x"1333", x"1725", x"1800", x"1FFF",
        x"2000", x"2940", x"2CD0", x"3000", x"3FFF", x"4000", x"4666", x"560A",
        x"6000", x"6766", x"7FFF", x"8000", x"002E", x"01B4", x"019C", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0400",
        x"A000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"1400", x"2800", x"5000", x"5000",
        x"7FFF", x"4000", x"2000", x"2000", x"08C4", x"00C4", x"F8C4", x"F8C4",
        x"0000", x"2666", x"5333", x"5333", x"00FC", x"011C", x"013C", x"015C",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0001", x"0007", x"0003", x"0008", x"0007", x"0001", x"0001", x"0001",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"000C", x"0018", x"0024", x"0030", x"003C", x"0048", x"0054",
        x"0060", x"0066", x"006C", x"0072", x"0078", x"007E", x"0084", x"008A",
        x"0090", x"009C", x"00A8", x"00B4", x"00C0", x"00CC", x"00D8", x"00E4",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"4000", x"42D5", x"45CB", x"48E2", x"4C1C", x"4F7B", x"52FF", x"56AC",
        x"5A82", x"5E84", x"62B4", x"6712", x"6BA2", x"7066", x"7560", x"7A93",
        x"02D5", x"02F6", x"0317", x"033A", x"035F", x"0384", x"03AD", x"03D6",
        x"0402", x"0430", x"045E", x"0490", x"04C4", x"04FA", x"0533", x"056C",
        x"0001", x"0002", x"0004", x"0008", x"0010", x"0020", x"0040", x"0080",
        x"0100", x"0200", x"0400", x"0800", x"1000", x"2000", x"4000", x"7FFF",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000"
        -- ]]]
    );
    -- rings: numbers that wait while the pipeline works
    signal r_r1  : t_r16 := (others => (others => '0'));
    signal r_r2  : t_r16 := (others => (others => '0'));
    signal r_r3  : t_r16 := (others => (others => '0'));
    signal r_cm0 : t_r16 := (others => (others => '0'));
    signal r_cm1 : t_r16 := (others => (others => '0'));

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_ua0 : signal is true;
    attribute no_rw_check of r_ua1 : signal is true;
    attribute no_rw_check of r_ua2 : signal is true;
    attribute no_rw_check of r_ub0 : signal is true;
    attribute no_rw_check of r_ub1 : signal is true;
    attribute no_rw_check of r_ub2 : signal is true;
    attribute no_rw_check of r_vy  : signal is true;
    attribute no_rw_check of r_vc  : signal is true;
    attribute no_rw_check of r_pd  : signal is true;
    attribute no_rw_check of r_r1  : signal is true;
    attribute no_rw_check of r_r2  : signal is true;
    attribute no_rw_check of r_r3  : signal is true;
    attribute no_rw_check of r_cm0 : signal is true;
    attribute no_rw_check of r_cm1 : signal is true;

    signal q_lg, q_an, q_co, q_sn, q_oc, q_lt : std_logic_vector(15 downto 0) := (others => '0');
    signal q_ua0, q_ua1, q_ua2, q_ub0, q_ub1, q_ub2 : std_logic_vector(15 downto 0) := (others => '0');
    signal q_vy, q_vc, q_r1, q_r2, q_r3, q_cm0, q_cm1 : std_logic_vector(15 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Timing, generated avid, input
    ---------------------------------------------------------------------------
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_cls  : std_logic_vector(2 downto 0) := "000";
    signal s_slow : std_logic := '0';                                -- 24 .. 30 fields a second (else 50 / 60)
    signal s_wm1  : unsigned(10 downto 0) := to_unsigned(1919, 11);  -- width - 1
    signal s_x0   : signed(14 downto 0) := to_signed(-15352, 15);    -- the first pixel's place
    signal s_y0   : signed(14 downto 0) := to_signed(-8632, 15);     -- the first line's
    signal s_dx   : unsigned(5 downto 0) := to_unsigned(16, 6);
    signal s_dy   : unsigned(6 downto 0) := to_unsigned(16, 7);
    signal s_lpo  : signed(15 downto 0) := to_signed(-9275, 16);     -- 2048 log2(pixels an octave of radius) - L
    signal s_lc   : unsigned(14 downto 0) := to_unsigned(17277, 15); -- below this L a floret is under 4 pixels wide
    signal s_lpq  : signed(15 downto 0) := (others => '0');          -- ... the same for a whorl of petals
    signal s_lh3  : unsigned(15 downto 0) := (others => '0');        -- the heart's edge + 300

    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_go   : std_logic;
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt  : unsigned(10 downto 0) := (others => '0');

    signal s1_y   : std_logic_vector(9 downto 0) := (others => '0');
    signal s1_u, s1_v : std_logic_vector(7 downto 0) := (others => '0');
    signal s1_hs, s1_vs, s1_fn : std_logic := '0';
    signal s_av8  : std_logic := '0';
    signal s_avd  : std_logic_vector(3 downto 0) := "0000";
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';                                -- field start (no avid for 1024 clocks)
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := "10011";          -- S7 .. S11
    signal s_xa, s_ya : signed(14 downto 0) := (others => '0');
    signal s_yy   : unsigned(1 downto 0) := "00";

    signal p_av   : std_logic_vector(C_E + 3 downto 8) := (others => '0');
    signal p_hs, p_vs : std_logic_vector(C_E + 3 downto 42) := (others => '1');
    signal p_xn   : std_logic_vector(20 downto 9) := (others => '0');
    signal p_h    : std_logic_vector(43 downto 23) := (others => '0');    -- inside the heart's circle
    signal p_sm   : std_logic_vector(37 downto 23) := (others => '0');    -- ... where the florets are too small to draw
    signal p_cen  : std_logic_vector(49 downto 34) := (others => '0');    -- the very middle
    signal p_cov  : std_logic_vector(44 downto 32) := (others => '0');    -- a petal or floret is here
    signal p_gnd  : std_logic_vector(48 downto 32) := (others => '0');    -- under this petal's edge lies the ground
    signal b_x23, b_x32, b_x46, b_yy, b_yy2 : unsigned(1 downto 0) := "00";
    signal b_p42, b_p43, b_p49 : std_logic := '0';                           -- an odd pixel is at that stage

    ---------------------------------------------------------------------------
    -- What the processor hands over (the first values: the Init settings)
    ---------------------------------------------------------------------------
    signal q_lout : unsigned(14 downto 0) := to_unsigned(26470, 15);    -- the tips' circle
    signal q_lh   : unsigned(14 downto 0) := to_unsigned(20230, 15);      -- the heart's edge
    signal q_invs : unsigned(13 downto 0) := to_unsigned(1404, 14);    -- 1024 / (a whorl in octaves)
    signal q_stg  : unsigned(1 downto 0)  := to_unsigned(0, 2);      -- 5, 10 or 20 petals a row
    signal q_rot  : unsigned(13 downto 0) := to_unsigned(23, 14);
    signal q_offb : unsigned(14 downto 0) := to_unsigned(16384, 15);    -- row B's place against A's
    signal q_offg : unsigned(10 downto 0) := to_unsigned(831, 11);    -- ... and how much further in, whorls x 2048
    signal q_gs   : unsigned(7 downto 0)  := to_unsigned(53, 8);       -- shade under an edge: on petals,
    signal q_gg   : unsigned(7 downto 0)  := to_unsigned(64, 8);       -- on the ground
    signal q_la   : unsigned(8 downto 0)  := to_unsigned(319, 9);       -- where the light stands, 512 = once round
    signal q_cg   : unsigned(6 downto 0)  := to_unsigned(0, 7);       -- the camera's share
    signal q_hy   : unsigned(9 downto 0)  := to_unsigned(752, 10);      -- the heart's colour
    signal q_hu   : signed(7 downto 0)    := to_signed(-70, 8);
    signal q_hv   : signed(7 downto 0)    := to_signed(34, 8);
    signal q_bg   : std_logic := '0';                                  -- white ground
    signal q_lpp  : signed(14 downto 0)   := to_signed(-2017, 15);
    signal q_capw : unsigned(13 downto 0) := to_unsigned(983, 14);    -- where a row's petals join, below their widest
    signal q_kfa  : unsigned(7 downto 0)  := to_unsigned(255, 8);      -- the room beside a petal that narrows
    signal q_kfb  : unsigned(7 downto 0)  := to_unsigned(255, 8);
    signal q_cy5  : unsigned(9 downto 0)  := to_unsigned(470, 10);     -- the very middle's colour
    signal q_cu5  : signed(9 downto 0)    := to_signed(-175, 10);
    signal q_cv5  : signed(9 downto 0)    := to_signed(85, 10);
    signal s_bank : std_logic := '0';                                    -- the tables' bank the picture reads

    ---------------------------------------------------------------------------
    -- The pixel path
    ---------------------------------------------------------------------------
    type t_u4x2  is array (0 to 1) of unsigned(3 downto 0);
    type t_u5x2  is array (0 to 1) of unsigned(4 downto 0);
    type t_u6x2  is array (0 to 1) of unsigned(5 downto 0);
    type t_u7x2  is array (0 to 1) of unsigned(6 downto 0);
    type t_u8x2  is array (0 to 1) of unsigned(7 downto 0);
    type t_u9x2  is array (0 to 1) of unsigned(8 downto 0);
    type t_u10x2 is array (0 to 1) of unsigned(9 downto 0);
    type t_u11x2 is array (0 to 1) of unsigned(10 downto 0);
    type t_u12x2 is array (0 to 1) of unsigned(11 downto 0);
    type t_s12x2 is array (0 to 1) of signed(11 downto 0);
    type t_u14x2 is array (0 to 1) of unsigned(13 downto 0);
    type t_u16x2 is array (0 to 1) of unsigned(15 downto 0);
    type t_s11x2 is array (0 to 1) of signed(10 downto 0);
    type t_s16x2 is array (0 to 1) of signed(15 downto 0);
    type t_s17x2 is array (0 to 1) of signed(16 downto 0);
    type t_s18x2 is array (0 to 1) of signed(17 downto 0);
    type t_v16x2 is array (0 to 1) of std_logic_vector(15 downto 0);
    subtype t_b2 is std_logic_vector(0 to 1);

    signal t9_m   : unsigned(13 downto 0) := (others => '0');
    signal t10_b   : unsigned(15 downto 0) := (others => '0');
    signal t10_g   : unsigned(1 downto 0) := "00";
    signal t11_m   : unsigned(13 downto 0) := (others => '0');
    signal t11_p, t12_p, t13_p : unsigned(3 downto 0) := (others => '0');
    signal t12_fr, t13_fr : unsigned(2 downto 0) := (others => '0');
    signal t13_lg : std_logic_vector(15 downto 0) := (others => '0');
    signal t14_lx, t15_lx, s_ly : unsigned(14 downto 0) := (others => '0');
    signal t15_d1, t15_d2 : signed(15 downto 0) := (others => '0');
    signal t16_sw, t17_sw, t18_sw, t19_sw, t20_sw, s_yn : std_logic := '0';
    signal t16_hi, t17_hi, t18_hi, t19_hi, t20_hi : unsigned(14 downto 0) := (others => '0');
    signal t16_ix : unsigned(7 downto 0) := (others => '0');
    signal t16_fr, t17_fr, t18_fr : unsigned(5 downto 0) := (others => '0');
    signal t18_an, t18_co : std_logic_vector(15 downto 0) := (others => '0');
    signal t19_pa, t19_pc : unsigned(4 downto 0) := (others => '0');
    signal t19_a0, t19_c0 : unsigned(10 downto 0) := (others => '0');
    signal t20_phi : unsigned(11 downto 0) := (others => '0');
    signal t20_co : unsigned(10 downto 0) := (others => '0');
    signal t21_l, t22_l : unsigned(14 downto 0) := (others => '0');
    signal t21_th, t22_thr : unsigned(13 downto 0) := (others => '0');
    signal t22_dlh, t22_dp, t22_dh, t23_ld : signed(15 downto 0) := (others => '0');
    signal t22_lts, t22_cen, t23_cen, t24_cen : std_logic := '0';
    signal t22_ang, t23_ang, t24_ang : unsigned(8 downto 0) := (others => '0');
    signal t23_hd, t24_hd : unsigned(7 downto 0) := (others => '0');
    signal t23_lp : signed(16 downto 0) := (others => '0');
    signal t23_g  : unsigned(13 downto 0) := (others => '0');
    signal t24_pa, t24_pb : signed(20 downto 0) := (others => '0');
    signal t24_pc : signed(19 downto 0) := (others => '0');
    signal t24_dome : signed(6 downto 0) := (others => '0');
    signal t24_ex : unsigned(3 downto 0) := (others => '0');
    signal t24_mant : unsigned(2 downto 0) := (others => '0');
    signal t25_pr : signed(29 downto 0) := (others => '0');
    signal t26_g0, t27_g0, t28_g0 : signed(17 downto 0) := (others => '0');
    signal t23_u  : unsigned(19 downto 0) := (others => '0');
    signal t24_pt, t24_p3, t25_p3, t26_p3, t27_p3 : t_u6x2 := (others => (others => '0'));
    signal t24_fr, t25_fr, t26_fr : t_u4x2 := (others => (others => '0'));
    signal t26_dp, t27_dp : t_u16x2 := (others => (others => '0'));
    signal t26_sl : t_s16x2 := (others => (others => '0'));
    signal t29_w3 : t_v16x2 := (others => (others => '0'));
    signal t27_sf : t_s16x2 := (others => (others => '0'));
    signal t28_dt : t_s17x2 := (others => (others => '0'));
    signal t28_oj : unsigned(10 downto 0) := (others => '0');
    signal t29_g : t_s18x2 := (others => (others => '0'));
    signal t29_dq, t30_dq, t30_aa : t_u12x2 := (others => (others => '0'));

    signal t30_cv, t31_cv, t31_far, t32_far, t33_far : t_b2 := "00";
    signal t30_fk, t31_fk, t32_fk, t33_fk : t_b2 := "00";
    signal t30_k, t31_k : t_u5x2 := (others => (others => '0'));
    signal t30_f, t31_f : t_u11x2 := (others => (others => '0'));
    signal t30_code, t31_code : t_u5x2 := (others => (others => '0'));
    signal t30_nt, t31_nt : t_u6x2 := (others => (others => '0'));
    signal t30_ds, t31_ds : t_u5x2 := (others => (others => '0'));
    signal t31_aa, t31_hg, t32_oa : t_u10x2 := (others => (others => '0'));
    signal t31_e2 : t_s11x2 := (others => (others => '0'));
    signal t32_e2, t33_e2 : t_s12x2 := (others => (others => '0'));
    signal t31_kge, t31_kge2, t31_kb1, t31_ka0 : std_logic := '0';
    signal t32_ob : t_u4x2 := (others => (others => '0'));
    signal t31_wq : t_u11x2 := (others => (others => '0'));
    signal t32_wqv : unsigned(10 downto 0) := (others => '0');
    signal t32_gt, t33_gt, t34_ok : t_b2 := "00";                        -- this row's next whorl lies above what is seen
    signal t32_vb : std_logic := '0';
    signal t32_kv : unsigned(4 downto 0) := (others => '0');
    signal t32_fv : unsigned(10 downto 0) := (others => '0');
    signal t32_csv : unsigned(3 downto 0) := (others => '0');
    signal t32_ntv, t33_ntv, t34_ntv, t35_ntv, t36_ntv : signed(5 downto 0) := (others => '0');
    signal t32_dsv, t33_dsv, t34_dsv, t35_dsv, t36_dsv : unsigned(4 downto 0) := (others => '0');
    signal t32_fkv, t33_fkv, t34_fkv, t35_fkv, t36_fkv : std_logic := '0';
    signal t32_pm : unsigned(3 downto 0) := (others => '0');
    signal t33_pp : t_u14x2 := (others => (others => '0'));
    signal t33_tq : unsigned(10 downto 0) := (others => '0');
    signal t34_e : t_u10x2 := (others => (others => '0'));
    signal t34_tq : unsigned(10 downto 0) := (others => '0');
    signal t34_hd, t35_hd, t36_hd : unsigned(7 downto 0) := (others => '0');
    signal t34_dome, t35_dome, t36_dome : signed(6 downto 0) := (others => '0');
    signal t35_em : unsigned(9 downto 0) := (others => '0');
    signal t35_none, t36_none : std_logic := '0';
    signal t35_gs : unsigned(7 downto 0) := (others => '0');
    signal t36_el, t36_eh : unsigned(13 downto 0) := (others => '0');
    signal t35_t8 : unsigned(7 downto 0) := (others => '0');
    type t_v7 is array (33 to 35) of unsigned(6 downto 0);
    signal p_v7 : t_v7 := (others => (others => '0'));                   -- the place along the petal, on its way to the colours
    signal t35_ex, t36_ex : unsigned(3 downto 0) := (others => '0');
    signal t35_mant : unsigned(2 downto 0) := (others => '0');
    signal t35_ang : unsigned(8 downto 0) := (others => '0');
    signal t36_as : std_logic_vector(1 downto 0) := "00";
    signal t36_tm : unsigned(11 downto 0) := (others => '0');
    signal t36_curl : signed(5 downto 0) := (others => '0');
    signal t37_sx, t37_ma, t38_s8, t39_s8 : unsigned(7 downto 0) := (others => '0');
    signal t37_nr : signed(6 downto 0) := (others => '0');
    signal t37_nt : signed(5 downto 0) := (others => '0');
    type t_a16 is array (37 to 47) of unsigned(4 downto 0);
    signal p_a16 : t_a16 := (others => (others => '0'));                 -- the petal's share of an edge's last pixel
    signal x_a16 : unsigned(4 downto 0);                                 -- ... at t45 (out of the ring)
    type t_ws is array (38 to 47) of unsigned(1 downto 0);
    signal p_ws : t_ws := (others => (others => '0'));                   -- how light the ground is under an edge here
    signal t37_sdm, t37_cdm, t38_sdm, t38_cdm : unsigned(6 downto 0) := (others => '0');
    signal t37_cds, t37_sds : std_logic := '0';
    signal t38_dm, t39_dm : unsigned(7 downto 0) := (others => '0');
    signal t38_dpos, t39_dpos, t40_dpos : unsigned(6 downto 0) := (others => '0');
    signal t38_nrs : signed(7 downto 0) := (others => '0');
    signal t38_nts : signed(6 downto 0) := (others => '0');
    signal t40_ml, t40_mh : unsigned(11 downto 0) := (others => '0');
    signal t39_c1l : signed(11 downto 0) := (others => '0');
    signal t39_c1h : signed(10 downto 0) := (others => '0');
    signal t39_c2l : signed(10 downto 0) := (others => '0');
    signal t39_c2h : signed(9 downto 0) := (others => '0');
    signal t41_sh : unsigned(5 downto 0) := (others => '0');
    signal t41_gf : std_logic := '0';
    signal t40_p1, t40_p2 : signed(14 downto 0) := (others => '0');
    signal t41_dif : unsigned(7 downto 0) := (others => '0');
    signal t43_occ, t44_occ : unsigned(7 downto 0) := (others => '0');
    signal t43_lv : unsigned(8 downto 0) := (others => '0');
    signal t44_ll, t44_lh : unsigned(12 downto 0) := (others => '0');
    signal t45_fin, t47_fin : unsigned(8 downto 0) := (others => '0');
    signal t46_fa : unsigned(12 downto 0) := (others => '0');
    signal t47_fc : unsigned(4 downto 0) := (others => '0');
    -- the colours
    signal t42_cy : unsigned(9 downto 0) := (others => '0');
    signal t42_cu, t42_cv, t43_cs, t44_cs : signed(7 downto 0) := (others => '0');
    signal t43_c0, t44_cyi : unsigned(9 downto 0) := (others => '0');
    signal t44_yb, t45_yb, t46_yb, t47_yb : unsigned(9 downto 0) := (others => '0');
    signal t44_cb, t45_cb, t46_cb, t47_cb : signed(7 downto 0) := (others => '0');
    signal t45_dy : signed(10 downto 0) := (others => '0');
    signal t45_dc : signed(8 downto 0) := (others => '0');
    signal t46_py : signed(15 downto 0) := (others => '0');
    signal t46_pc : signed(13 downto 0) := (others => '0');
    signal t48_yl : unsigned(14 downto 0) := (others => '0');
    signal t48_yh : unsigned(13 downto 0) := (others => '0');
    signal t48_pc : signed(12 downto 0) := (others => '0');
    signal t48_g  : unsigned(10 downto 0) := (others => '0');
    signal t49_y, t50_y : unsigned(9 downto 0) := (others => '0');
    signal t49_c : signed(9 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- The processor
    ---------------------------------------------------------------------------
    signal c_on   : std_logic := '0';
    signal c_ph   : unsigned(1 downto 0) := "00";
    signal c_pc   : unsigned(C_PMA - 1 downto 0) := (others => '0');
    signal c_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal c_ad   : unsigned(8 downto 0);
    signal c_xr   : std_logic_vector(8 downto 0) := (others => '0');
    signal c_in, c_m : std_logic_vector(15 downto 0) := (others => '0');
    signal c_a    : signed(16 downto 0) := (others => '0');
    signal c_qq   : unsigned(15 downto 0) := (others => '0');
    signal c_cnt  : unsigned(5 downto 0) := (others => '0');
    signal c_we, c_ow, c_ex, c_mu : std_logic := '0';
    signal c_ng   : std_logic;
    signal c_wd   : unsigned(1 downto 0) := "00";                    -- field starts it has run through
    signal c_q5   : std_logic_vector(4 downto 0) := (others => '0');
    signal c_q8   : std_logic_vector(7 downto 0) := (others => '0');
    signal s_pmq, s_pgq, s_kyq : std_logic_vector(15 downto 0) := (others => '0');
    signal w_x, w_rg, w_flip, w_fin, w_t0, w_t1, w_t2, w_t2f, w_q5, w_q8, w_v0, w_v1 : std_logic;
    signal w_ta : unsigned(7 downto 0);
    signal a_oc, a_a0, a_a3, a_b0, a_b3, a_vt : unsigned(7 downto 0);
    signal w_va : unsigned(7 downto 0);
    signal w_d2 : std_logic_vector(15 downto 0);
    signal w_dy, w_dc : std_logic_vector(15 downto 0);

    ---------------------------------------------------------------------------
    -- Output
    ---------------------------------------------------------------------------
    signal s_ey   : unsigned(9 downto 0) := (others => '0');         -- light, 0 .. 1023
    signal s_eu, s_ev : signed(9 downto 0) := (others => '0');       -- colour, Cb and Cr
    signal s_oy0, s_oy1, s_oy2, s_oyf : unsigned(9 downto 0) := (others => '0');
    signal s_ou0, s_ou1, s_ou2, s_ouf : signed(9 downto 0) := (others => '0');
    signal s_ov0, s_ov1, s_ov2, s_ovf : signed(9 downto 0) := (others => '0');
    signal s_out  : t_video_stream_yuv444_30b;

begin
    ---------------------------------------------------------------------------
    -- Timing class (free running) and what follows from it
    ---------------------------------------------------------------------------
    p_tid : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            case to_integer(unsigned(s_tid)) is
                when 0 =>                                                          -- 480i
                    s_cls <= "100"; s_wm1 <= to_unsigned(719, 11);
                when 4 =>                                                          -- 480p
                    s_cls <= "011"; s_wm1 <= to_unsigned(719, 11);
                when 8 =>                                                          -- 576i
                    s_cls <= "110"; s_wm1 <= to_unsigned(719, 11);
                when 12 =>                                                         -- 576p
                    s_cls <= "101"; s_wm1 <= to_unsigned(719, 11);
                when 5 | 6 | 14 =>                                                 -- 720p
                    s_cls <= "010"; s_wm1 <= to_unsigned(1279, 11);
                when 1 | 2 | 10 =>                                                 -- 1080i
                    s_cls <= "001"; s_wm1 <= to_unsigned(1919, 11);
                when others =>                                                     -- 1080p
                    s_cls <= "000"; s_wm1 <= to_unsigned(1919, 11);
            end case;
            case to_integer(unsigned(s_tid)) is
                when 11 | 3 | 9 | 7 | 13 | 15 => s_slow <= '1';                -- 24 .. 30 fields a second
                when others                   => s_slow <= '0';
            end case;
            if s_cls = "000" or s_cls = "001" or s_cls = "010" then
            else
            end if;
            -- a pixel's and a line's step in sixteenths of a line of 1080, the first pixel's and line's place, and two
            -- logarithms of the pixel's size
            case s_cls is
                when "000" =>
                    s_x0 <= to_signed(-15352, 15); s_dx <= to_unsigned(16, 6); s_y0 <= to_signed(-8632, 15); s_dy <= to_unsigned(16, 7);
                    s_lpo <= to_signed(-9275, 16); s_lc <= to_unsigned(17277, 15);
                when "001" =>
                    s_x0 <= to_signed(-15352, 15); s_dx <= to_unsigned(16, 6); s_y0 <= to_signed(-8624, 15); s_dy <= to_unsigned(32, 7);
                    s_lpo <= to_signed(-11323, 16); s_lc <= to_unsigned(19325, 15);
                when "010" =>
                    s_x0 <= to_signed(-15348, 15); s_dx <= to_unsigned(24, 6); s_y0 <= to_signed(-8628, 15); s_dy <= to_unsigned(24, 7);
                    s_lpo <= to_signed(-10473, 16); s_lc <= to_unsigned(18475, 15);
                when "011" =>
                    s_x0 <= to_signed(-11504, 15); s_dx <= to_unsigned(32, 6); s_y0 <= to_signed(-8622, 15); s_dy <= to_unsigned(36, 7);
                    s_lpo <= to_signed(-11671, 16); s_lc <= to_unsigned(19673, 15);
                when "100" =>
                    s_x0 <= to_signed(-11504, 15); s_dx <= to_unsigned(32, 6); s_y0 <= to_signed(-8604, 15); s_dy <= to_unsigned(72, 7);
                    s_lpo <= to_signed(-13719, 16); s_lc <= to_unsigned(21721, 15);
                when "101" =>
                    s_x0 <= to_signed(-11504, 15); s_dx <= to_unsigned(32, 6); s_y0 <= to_signed(-8625, 15); s_dy <= to_unsigned(30, 7);
                    s_lpo <= to_signed(-11132, 16); s_lc <= to_unsigned(19134, 15);
                when others =>
                    s_x0 <= to_signed(-11504, 15); s_dx <= to_unsigned(32, 6); s_y0 <= to_signed(-8610, 15); s_dy <= to_unsigned(60, 7);
                    s_lpo <= to_signed(-13180, 16); s_lc <= to_unsigned(21182, 15);
            end case;
            s_lpq <= s_lpo + resize(q_lpp, 16);
            s_lh3 <= resize(q_lh, 16) + 300;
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
    -- Input latch (inside the program U is Cb and V is Cr; the hardware has them the other way round), field start, the
    -- pixel's place
    ---------------------------------------------------------------------------
    p_in : process(clk)
    begin
        if rising_edge(clk) then
            s1_y  <= data_in.y;
            s1_u  <= (not data_in.v(9)) & data_in.v(8 downto 2);
            s1_v  <= (not data_in.u(9)) & data_in.u(8 downto 2);
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            s_avd <= s_avd(2 downto 0) & g_avid;
            s_av8 <= s_avd(3);
            s_wp  <= s_wp + 1;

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

            -- across: the first pixel's place in the clock in which it is at t8, then a step a clock
            if s_avd(3) = '1' and s_av8 = '0' then
                s_xa <= s_x0;
            else
                s_xa <= s_xa + signed(resize(s_dx, 15));
            end if;
            -- down: the next line's place and number, changed when a line has ended (active lines only)
            if s_fld = '1' then
                s_ya <= s_y0;
                s_yy <= "00";
            elsif s_avd(3) = '0' and s_av8 = '1' then
                s_ya <= s_ya + signed(resize(s_dy, 15));
                s_yy <= s_yy + 1;
            end if;
        end if;
    end process;
    p_av(8) <= s_av8;

    ---------------------------------------------------------------------------
    -- Table reads
    ---------------------------------------------------------------------------
    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            q_lg <= r_lg(to_integer(t11_m(13 downto 6)));
            q_an <= r_an(to_integer(t16_ix));
            q_co <= r_co(to_integer(t16_ix));
            q_sn <= r_sn(to_integer(t35_ang(7 downto 0)));
            q_oc <= r_oc(to_integer(a_oc));
            q_lt <= r_lt(to_integer(t41_dif));
        end if;
    end process;

    a_oc <= '0' & t41_gf & t41_sh;
    a_a0 <= s_bank & p_h(24) & t24_pt(0);
    a_a3 <= s_bank & p_h(27) & t27_p3(0);
    a_b0 <= s_bank & p_h(24) & t24_pt(1);
    a_b3 <= s_bank & p_h(27) & t27_p3(1);
    a_vt <= s_bank & unsigned(q_r1(6 downto 0));
    x_a16 <= unsigned(q_r1(11 downto 7));

    -- the outlines, written by the processor into the bank the picture does not read
    w_ta <= (not s_bank) & '0' & unsigned(c_xr(5 downto 0));
    w_d2 <= (c_q5 & c_q8(5 downto 0) & std_logic_vector(c_a(4 downto 0))) when w_t2 = '1' else
            (std_logic_vector(c_a(9 downto 5)) & "100000" & std_logic_vector(c_a(4 downto 0)));
    p_rua0 : process(clk)
    begin
        if rising_edge(clk) then
            if w_t0 = '1' and c_xr(6) = '0' then
                r_ua0(to_integer(w_ta)) <= std_logic_vector(c_a(15 downto 0));
            end if;
            q_ua0 <= r_ua0(to_integer(a_a0));
        end if;
    end process;
    p_rua1 : process(clk)
    begin
        if rising_edge(clk) then
            if w_t1 = '1' and c_xr(6) = '0' then
                r_ua1(to_integer(w_ta)) <= std_logic_vector(c_a(15 downto 0));
            end if;
            q_ua1 <= r_ua1(to_integer(a_a0));
        end if;
    end process;
    p_rua2 : process(clk)
    begin
        if rising_edge(clk) then
            if (w_t2 = '1' or w_t2f = '1') and c_xr(6) = '0' then
                r_ua2(to_integer(w_ta)) <= w_d2;
            end if;
            q_ua2 <= r_ua2(to_integer(a_a3));
        end if;
    end process;
    p_rub0 : process(clk)
    begin
        if rising_edge(clk) then
            if w_t0 = '1' and c_xr(6) = '1' then
                r_ub0(to_integer(w_ta)) <= std_logic_vector(c_a(15 downto 0));
            end if;
            q_ub0 <= r_ub0(to_integer(a_b0));
        end if;
    end process;
    p_rub1 : process(clk)
    begin
        if rising_edge(clk) then
            if w_t1 = '1' and c_xr(6) = '1' then
                r_ub1(to_integer(w_ta)) <= std_logic_vector(c_a(15 downto 0));
            end if;
            q_ub1 <= r_ub1(to_integer(a_b0));
        end if;
    end process;
    p_rub2 : process(clk)
    begin
        if rising_edge(clk) then
            if (w_t2 = '1' or w_t2f = '1') and c_xr(6) = '1' then
                r_ub2(to_integer(w_ta)) <= w_d2;
            end if;
            q_ub2 <= r_ub2(to_integer(a_b3));
        end if;
    end process;

    -- the colours along a petal
    w_va <= (not s_bank) & unsigned(c_xr(6 downto 0));
    w_dy <= std_logic_vector(c_a(9 downto 0)) & c_q8(5 downto 0);
    w_dc <= c_q8 & std_logic_vector(c_a(7 downto 0));
    p_rvy : process(clk)
    begin
        if rising_edge(clk) then
            if w_v0 = '1' then
                r_vy(to_integer(w_va)) <= w_dy;
            end if;
            q_vy <= r_vy(to_integer(a_vt));
        end if;
    end process;
    p_rvc : process(clk)
    begin
        if rising_edge(clk) then
            if w_v1 = '1' then
                r_vc(to_integer(w_va)) <= w_dc;
            end if;
            q_vc <= r_vc(to_integer(a_vt));
        end if;
    end process;

    -- rings. A number written from stage W and read d places back is in a flip-flop again at stage W + 2 + d.
    p_rr1 : process(clk)                                                  -- seven stages on: the place along the petal t35 -> t42,
    begin                                                                 -- a16 and ws t38 -> t45, the very middle t34 -> t41 -> t48
        if rising_edge(clk) then
            r_r1(to_integer(s_wp)) <= q_r1(14) & p_cen(34) & std_logic_vector(p_ws(38)) & std_logic_vector(p_a16(38)) & std_logic_vector(p_v7(35));
            q_r1 <= r_r1(to_integer(s_wp - 6));
        end if;
    end process;
    p_rr2 : process(clk)                                                  -- t24 -> t34
    begin
        if rising_edge(clk) then
            r_r2(to_integer(s_wp)) <= std_logic_vector(t24_hd) & std_logic_vector(t24_dome) & t24_cen;
            q_r2 <= r_r2(to_integer(s_wp - 8));
        end if;
    end process;
    p_rr3 : process(clk)                                                  -- t24 -> t35
    begin
        if rising_edge(clk) then
            r_r3(to_integer(s_wp)) <= std_logic_vector(t24_ex) & std_logic_vector(t24_mant) & std_logic_vector(t24_ang);
            q_r3 <= r_r3(to_integer(s_wp - 9));
        end if;
    end process;
    p_rcm0 : process(clk)                                                 -- the camera and the syncs: data_in + 1 -> t42
    begin
        if rising_edge(clk) then
            r_cm0(to_integer(s_wp)) <= "0000" & s1_vs & s1_hs & s1_y;
            q_cm0 <= r_cm0(to_integer(s_wp - 40));
        end if;
    end process;
    p_rcm1 : process(clk)
    begin
        if rising_edge(clk) then
            r_cm1(to_integer(s_wp)) <= s1_u & s1_v;
            q_cm1 <= r_cm1(to_integer(s_wp - 40));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The pixel path
    ---------------------------------------------------------------------------
    p_px : process(clk)
        variable v_c15  : signed(14 downto 0);
        variable v_u16  : unsigned(15 downto 0);
        variable v_q2   : unsigned(1 downto 0);
        variable v_p7   : unsigned(6 downto 0);
        variable v_p11  : unsigned(10 downto 0);
        variable v_sw   : std_logic;
        variable v_ad   : unsigned(14 downto 0);
        variable v_ng   : std_logic;
        variable v_s    : std_logic;
        variable v_k2   : unsigned(1 downto 0);
        variable v_ph   : unsigned(13 downto 0);
        variable v_t15  : unsigned(14 downto 0);
        variable v_h    : std_logic;
        variable v_n16  : signed(15 downto 0);
        variable v_lo   : signed(15 downto 0);
        variable v_x11  : unsigned(10 downto 0);
        variable v_t13  : unsigned(12 downto 0);
        variable v_t14  : unsigned(13 downto 0);
        variable v_dh   : signed(11 downto 0);
        variable v_dq   : signed(11 downto 0);
        variable v_e6   : unsigned(4 downto 0);
        variable v_tw   : signed(19 downto 0);
        variable v_g20  : signed(19 downto 0);
        variable v_a20, v_b20 : unsigned(19 downto 0);
        variable v_uu   : unsigned(20 downto 0);
        variable v_ob   : unsigned(14 downto 0);
        variable v_s11  : unsigned(10 downto 0);
        variable v_by   : unsigned(3 downto 0);
        variable v_nn   : unsigned(6 downto 0);
        variable v_col  : unsigned(6 downto 0);
        variable v_m8   : unsigned(7 downto 0);
        variable v_c2   : unsigned(7 downto 0);
        variable v_sf   : signed(19 downto 0);
        variable v_w13  : unsigned(12 downto 0);
        variable v_q15  : unsigned(14 downto 0);
        variable v_s12  : unsigned(11 downto 0);
        variable v_q9   : unsigned(8 downto 0);
        variable v_d5   : signed(4 downto 0);
        variable v_p9   : signed(8 downto 0);
        variable v_h5   : signed(4 downto 0);
        variable v_sp   : unsigned(3 downto 0);
        variable v_jg   : unsigned(3 downto 0);
        variable v_j8   : unsigned(7 downto 0);
        variable v_gt   : signed(17 downto 0);
        variable v_g    : signed(17 downto 0);
        variable v_n18  : signed(17 downto 0);
        variable v_aa   : unsigned(9 downto 0);
        variable v_h17  : signed(16 downto 0);
        variable v_c6   : unsigned(5 downto 0);
        variable v_vb, v_cov, v_cvo : std_logic;
        variable v_kv   : unsigned(4 downto 0);
        variable v_kf   : unsigned(7 downto 0);
        variable v_p18  : unsigned(17 downto 0);
        variable v_pr   : unsigned(9 downto 0);
        variable v_hq   : unsigned(7 downto 0);
        variable v_q19  : unsigned(18 downto 0);
        variable v_v20  : signed(19 downto 0);
        variable v_gs   : unsigned(7 downto 0);
        variable v_sx   : unsigned(11 downto 0);
        variable v_r16  : unsigned(15 downto 0);
        variable v_r14  : unsigned(13 downto 0);
        variable v_rim  : unsigned(6 downto 0);
        variable v_tq8  : unsigned(7 downto 0);
        variable v_s16  : unsigned(15 downto 0);
        variable v_q12  : unsigned(11 downto 0);
        variable v_c11  : unsigned(10 downto 0);
        variable v_cu   : signed(6 downto 0);
        variable v_s10  : unsigned(9 downto 0);
        variable v_sxf  : unsigned(7 downto 0);
        variable v_d1, v_d2, v_m : unsigned(7 downto 0);
        variable v_pet  : std_logic;
        variable v_q7   : unsigned(6 downto 0);
        variable v_t7   : unsigned(6 downto 0);
        variable v_t8   : unsigned(7 downto 0);
        variable v_sv   : unsigned(12 downto 0);
        variable v_cdv  : unsigned(4 downto 0);
        variable v_c12b : unsigned(11 downto 0);
        variable v_cu8  : signed(7 downto 0);
        variable v_w9   : unsigned(8 downto 0);
        variable v_m16  : unsigned(15 downto 0);
        variable v_sh11 : unsigned(10 downto 0);
        variable v_ds   : signed(15 downto 0);
        variable v_df   : signed(15 downto 0);
        variable v_l17  : unsigned(16 downto 0);
        variable v_s17  : signed(16 downto 0);
        variable v_x18  : unsigned(17 downto 0);
        variable v_d10  : signed(9 downto 0);
        variable v_f18  : signed(17 downto 0);
        variable v_f12  : signed(11 downto 0);
        variable v_fg   : unsigned(8 downto 0);
        variable v_cy   : signed(10 downto 0);
        variable v_c12  : unsigned(11 downto 0);
        variable v_y17  : signed(16 downto 0);
        variable v_y12  : signed(11 downto 0);
        variable v_u15  : signed(14 downto 0);
        variable v_u10  : signed(9 downto 0);
        variable v_y19  : unsigned(18 downto 0);
        variable v_c17  : signed(16 downto 0);
        variable v_y11  : unsigned(10 downto 0);
        variable v_d13, v_h13, v_c13 : signed(12 downto 0);
        variable v_sd, v_ep : unsigned(9 downto 0);
        variable v_p12, v_y12u : unsigned(11 downto 0);
        variable v_m11  : unsigned(10 downto 0);
        variable v_u12  : unsigned(11 downto 0);
        variable v_p13  : unsigned(12 downto 0);
        variable v_r12  : unsigned(11 downto 0);
        variable v_f9   : unsigned(8 downto 0);
        variable v_f10  : unsigned(9 downto 0);
        variable v_b5   : unsigned(4 downto 0);
        variable v_g11  : unsigned(10 downto 0);
        variable v_cg   : unsigned(5 downto 0);
        variable v_c10  : signed(9 downto 0);
        variable v_c11s : signed(10 downto 0);
    begin
        if rising_edge(clk) then
            ---------------------------------------------------------------- flags and counters that go along
            p_av(C_E + 3 downto 9) <= p_av(C_E + 2 downto 8);
            p_hs(C_E + 3 downto 43) <= p_hs(C_E + 2 downto 42);
            p_vs(C_E + 3 downto 43) <= p_vs(C_E + 2 downto 42);
            p_xn(20 downto 10) <= p_xn(19 downto 9);
            p_h(43 downto 24) <= p_h(42 downto 23);
            p_sm(37 downto 24) <= p_sm(36 downto 23);
            p_cen(49) <= q_r1(15);
            p_cov(44 downto 33) <= p_cov(43 downto 32);
            p_gnd(48 downto 33) <= p_gnd(47 downto 32);
            -- the pixel's place across, modulo 4, where the dither is used; the line's number, held while a line is in the path
            if p_av(22) = '1' and p_av(23) = '1' then b_x23 <= b_x23 + 1; else b_x23 <= "00"; end if;
            if p_av(31) = '1' and p_av(32) = '1' then b_x32 <= b_x32 + 1; else b_x32 <= "00"; end if;
            if p_av(45) = '1' and p_av(46) = '1' then b_x46 <= b_x46 + 1; else b_x46 <= "00"; end if;
            if p_av(41) = '1' and p_av(42) = '1' then b_p42 <= not b_p42; else b_p42 <= '0'; end if;
            if p_av(42) = '1' and p_av(43) = '1' then b_p43 <= not b_p43; else b_p43 <= '0'; end if;
            if p_av(48) = '1' and p_av(49) = '1' then b_p49 <= not b_p49; else b_p49 <= '0'; end if;
            if p_av(34) = '0' then
                b_yy <= s_yy;
            end if;
            if p_av(46) = '0' then
                b_yy2 <= b_yy;
            end if;

            ---------------------------------------------------------------- t9 .. t14: 2048 log2 |place|. Between the lines
            -- the same circuit takes the line's place down, and what comes out is kept for the line (s_ly).
            if s_av8 = '1' then
                v_c15 := s_xa;
            else
                v_c15 := s_ya;
            end if;
            p_xn(9) <= s_xa(14);
            if v_c15(14) = '1' then
                v_c15 := -v_c15;
            end if;
            t9_m <= unsigned(v_c15(13 downto 0));
            -- t10, t11: the highest 1 to the top, in two steps
            v_u16 := "00" & t9_m;
            if v_u16(15 downto 12) /= "0000" then
                t10_b <= v_u16;                             t10_g <= "11";
            elsif v_u16(11 downto 8) /= "0000" then
                t10_b <= v_u16(11 downto 0) & "0000";       t10_g <= "10";
            elsif v_u16(7 downto 4) /= "0000" then
                t10_b <= v_u16(7 downto 0) & "00000000";    t10_g <= "01";
            else
                t10_b <= v_u16(3 downto 0) & "000000000000"; t10_g <= "00";
            end if;
            if t10_b(15) = '1' then
                v_u16 := t10_b;                             v_q2 := "11";
            elsif t10_b(14) = '1' then
                v_u16 := t10_b(14 downto 0) & '0';          v_q2 := "10";
            elsif t10_b(13) = '1' then
                v_u16 := t10_b(13 downto 0) & "00";         v_q2 := "01";
            else
                v_u16 := t10_b(12 downto 0) & "000";        v_q2 := "00";
            end if;
            t11_m <= v_u16(14 downto 1);
            t11_p <= t10_g & v_q2;
            -- t12: the table's word (q_lg); t13: in flip-flops
            t12_fr  <= t11_m(5 downto 3);
            t12_p   <= t11_p;
            t13_lg <= q_lg;
            t13_fr <= t12_fr;
            t13_p  <= t12_p;
            -- t14
            v_p7   := f_mulu(unsigned(t13_lg(3 downto 0)), t13_fr);
            t14_lx <= (t13_p & unsigned(t13_lg(14 downto 4))) + resize(v_p7(6 downto 3), 15);
            if p_av(14) = '0' then
                s_ly <= t14_lx;
            end if;

            ---------------------------------------------------------------- t15 .. t21: radius and angle
            t15_d1 <= signed(resize(t14_lx, 16)) - signed(resize(s_ly, 16));
            t15_d2 <= signed(resize(s_ly, 16)) - signed(resize(t14_lx, 16));
            t15_lx <= t14_lx;
            -- t16: the difference's size -> the tables' place
            v_sw := t15_d1(15);
            if v_sw = '1' then
                v_ad   := unsigned(t15_d2(14 downto 0));
                t16_hi <= s_ly;
            else
                v_ad   := unsigned(t15_d1(14 downto 0));
                t16_hi <= t15_lx;
            end if;
            t16_sw <= v_sw;
            case to_integer(v_ad(14 downto 13)) is
                when 0 =>
                    t16_ix <= '0' & v_ad(12 downto 6);
                    t16_fr <= v_ad(5 downto 0);
                when 3 =>
                    t16_ix <= (others => '1');
                    t16_fr <= (others => '1');
                when others =>
                    t16_ix <= '1' & v_ad(14) & v_ad(12 downto 7);
                    t16_fr <= v_ad(6 downto 1);
            end case;
            -- t17: the words; t18: in flip-flops
            t17_hi <= t16_hi; t17_sw <= t16_sw; t17_fr <= t16_fr;
            t18_an <= q_an;   t18_co <= q_co;
            t18_hi <= t17_hi; t18_sw <= t17_sw; t18_fr <= t17_fr;
            -- t19: how far between two entries
            v_p11  := f_mulu(unsigned(t18_an(4 downto 0)), t18_fr);
            t19_pa <= v_p11(10 downto 6);
            v_p11  := f_mulu(unsigned(t18_co(4 downto 0)), t18_fr);
            t19_pc <= v_p11(10 downto 6);
            t19_a0 <= unsigned(t18_an(15 downto 5));
            t19_c0 <= unsigned(t18_co(15 downto 5));
            t19_hi <= t18_hi; t19_sw <= t18_sw;
            -- t20
            t20_phi <= resize(t19_a0, 12) + 1 - resize(t19_pa, 12);
            t20_co  <= t19_c0 - resize(t19_pc, 11);
            t20_hi  <= t19_hi; t20_sw <= t19_sw;
            if p_av(20) = '0' then
                s_yn <= s_ya(14);
            end if;
            -- t21: L; the angle by the quadrant and by which of the two places is the larger
            t21_l <= t20_hi + resize(t20_co, 15);
            v_ng  := p_xn(20) xor s_yn;
            v_s   := v_ng xor t20_sw;
            v_k2  := p_xn(20) & '0';
            if t20_sw = '1' then
                if v_ng = '1' then
                    v_k2 := v_k2 + 3;
                else
                    v_k2 := v_k2 + 1;
                end if;
            end if;
            v_ph := resize(t20_phi, 14);
            if v_s = '1' then
                v_ph := not v_ph;
            end if;
            v_t15  := (v_ph & '1') + (v_k2 & "000000000000" & v_s);
            t21_th <= v_t15(14 downto 1);

            ---------------------------------------------------------------- t22 .. t28: inside the heart or among the petals;
            -- the depth below the tips' circle in octaves (Ld) and in whorls (G0); the place round the flower
            t22_dlh <= signed(resize(t21_l, 16)) - signed(resize(q_lh, 16));
            t22_dp  <= signed(resize(q_lout, 16)) - signed(resize(t21_l, 16));
            t22_dh  <= signed(s_lh3) - signed(resize(t21_l, 16));
            t22_thr <= t21_th + q_rot;
            if t21_l < s_lc then t22_lts <= '1'; else t22_lts <= '0'; end if;
            if t21_l(14 downto 12) < 3 then t22_cen <= '1'; else t22_cen <= '0'; end if;
            t22_l   <= t21_l;
            t22_ang <= t21_th(13 downto 5) - q_la;
            -- t23
            v_h := t22_dlh(15);
            p_h(23) <= v_h;
            if v_h = '1' then
                t23_ld <= t22_dh;
            else
                t23_ld <= t22_dp;
            end if;
            v_n16 := -t22_dlh;
            if v_h = '1' then                                             -- how far inside the heart's edge, or outside it
                if v_n16(15 downto 8) /= "00000000" then
                    t23_hd <= (others => '1');
                else
                    t23_hd <= unsigned(v_n16(7 downto 0));
                end if;
            else
                if t22_dlh(14 downto 10) /= "00000" then
                    t23_hd <= (others => '1');
                else
                    t23_hd <= unsigned(t22_dlh(9 downto 2));
                end if;
            end if;
            p_sm(23) <= v_h and t22_lts;
            t23_cen  <= t22_cen;
            if v_h = '1' then
                v_lo  := s_lpo;
                t23_g <= to_unsigned(2226, 14);
            else
                v_lo  := s_lpq;
                t23_g <= q_invs;
            end if;
            t23_lp  <= signed(resize(t22_l, 17)) + resize(v_lo, 17);
            t23_ang <= t22_ang;
            -- ... and the place round the flower in petals' places (x 16384)
            if v_h = '1' then                                             -- 34 florets
                v_a20 := shift_left(resize(t22_thr, 20), 5);
                v_b20 := shift_left(resize(t22_thr, 20), 1);
            else                                                          -- 5, 10 or 20 petals
                case to_integer(q_stg) is
                    when 0 =>
                        v_a20 := shift_left(resize(t22_thr, 20), 2);
                        v_b20 := resize(t22_thr, 20);
                    when 1 =>
                        v_a20 := shift_left(resize(t22_thr, 20), 3);
                        v_b20 := shift_left(resize(t22_thr, 20), 1);
                    when others =>
                        v_a20 := shift_left(resize(t22_thr, 20), 4);
                        v_b20 := shift_left(resize(t22_thr, 20), 2);
                end case;
            end if;
            t23_u <= v_a20 + v_b20;
            -- t24: Ld x 1024 / S in three parts; the dome of the heart; how many pixels a whorl is here
            t24_pa <= f_mul(t23_ld, t23_g(4 downto 0));
            t24_pb <= f_mul(t23_ld, t23_g(9 downto 5));
            t24_pc <= f_mul(t23_ld, t23_g(13 downto 10));
            v_x11 := unsigned(t23_ld(15 downto 5)) xor "10000000000";     -- (Ld / 32) + 1024
            v_t13 := shift_left(resize(v_x11, 13), 1) + resize(v_x11, 13);   -- x 3
            v_dh  := to_signed(432, 12) - signed(resize(v_t13(12 downto 3), 12));
            if v_dh > 24 then                                             -- (a flat dome: the florets show on the lit side too)
                v_dh := to_signed(24, 12);
            elsif v_dh < -31 then
                v_dh := to_signed(-31, 12);
            end if;
            if p_h(23) = '1' then
                t24_dome <= v_dh(6 downto 0);
            else
                t24_dome <= (others => '0');
            end if;
            if t23_lp(16) = '1' then
                t24_ex <= "1111";
            elsif unsigned(t23_lp(15 downto 11)) > 10 then
                t24_ex <= "1010";
            else
                t24_ex <= unsigned(t23_lp(14 downto 11));
            end if;
            t24_mant <= unsigned(t23_lp(10 downto 8));
            t24_hd   <= t23_hd;
            t24_cen  <= t23_cen;
            t24_ang  <= t23_ang;
            -- t25
            t25_pr  <= resize(t24_pa, 30) + shift_left(resize(t24_pb, 30), 5) + shift_left(resize(t24_pc, 30), 10);
            -- t26: G0, which then waits two stages for the outline
            v_g20 := t25_pr(29 downto 10);
            if v_g20 < -16384 then
                t26_g0 <= to_signed(-16384, 18);
            elsif v_g20 > 65535 then
                t26_g0 <= to_signed(65535, 18);
            else
                t26_g0 <= v_g20(17 downto 0);
            end if;
            t27_g0 <= t26_g0;
            t28_g0 <= t27_g0;

            ---------------------------------------------------------------- t24 .. t29: the two rows' outlines here
            v_by := f_bay(b_yy, b_x23);
            for p in 0 to 1 loop
                if p = 0 then
                    v_uu := resize(t23_u, 21) + 8192;
                else
                    if p_h(23) = '1' then
                        v_ob := to_unsigned(16384, 15);
                    else
                        v_ob := q_offb;
                    end if;
                    v_uu := resize(t23_u, 21) + resize(v_ob, 21);
                end if;
                t24_pt(p) <= v_uu(13 downto 8);
                t24_fr(p) <= v_uu(7 downto 4);
                v_s11 := resize(v_uu(13 downto 4), 11) + resize(v_by, 11);     -- the third word is read at a dithered place
                if v_s11(10) = '1' then
                    t24_p3(p) <= (others => '1');
                else
                    t24_p3(p) <= v_s11(9 downto 4);
                end if;
            end loop;
            -- t25: the words; t26: in flip-flops
            t25_fr <= t24_fr;
            t25_p3 <= t24_p3;
            t26_dp(0) <= unsigned(q_ua0); t26_sl(0) <= signed(q_ua1);
            t26_dp(1) <= unsigned(q_ub0); t26_sl(1) <= signed(q_ub1);
            t26_fr <= t25_fr;
            t26_p3 <= t25_p3;
            -- t27: between two points of the outline
            for p in 0 to 1 loop
                v_sf := f_mul(t26_sl(p), t26_fr(p));
                t27_sf(p) <= v_sf(19 downto 4);
                t27_dp(p) <= t26_dp(p);
            end loop;
            t27_p3 <= t26_p3;
            -- t28: the outline's depth here; what row B's tips' circle is below row A's. (The third word of the outline is
            -- read now: its place across was dithered at t24.)
            for p in 0 to 1 loop
                t28_dt(p) <= signed(resize(t27_dp(p), 17)) + resize(t27_sf(p), 17);
            end loop;
            if p_h(27) = '1' then
                t28_oj <= to_unsigned(1024, 11);
            else
                t28_oj <= q_offg;
            end if;
            -- t29: against the outline (G), whorls x 2048; the outline's depth in whorls x 512
            for p in 0 to 1 loop
                if p = 0 then
                    v_gt := t28_g0;
                else
                    v_gt := t28_g0 - signed(resize(t28_oj, 18));
                end if;
                t29_g(p) <= v_gt - resize(t28_dt(p), 18);
                if t28_dt(p)(16) = '1' then
                    t29_dq(p) <= (others => '0');
                elsif t28_dt(p)(15 downto 14) /= "00" then
                    t29_dq(p) <= (others => '1');
                else
                    t29_dq(p) <= unsigned(t28_dt(p)(13 downto 2));
                end if;
            end loop;
            t29_w3(0) <= q_ua2;
            t29_w3(1) <= q_ub2;

            ---------------------------------------------------------------- t30 .. t32: which whorl covers the pixel, how
            -- far the next whorl's edge is above it
            for p in 0 to 1 loop
                v_g := t29_g(p);
                t30_cv(p) <= not v_g(17);
                if v_g(17) = '1' then
                    t30_k(p) <= (others => '0');
                elsif v_g(16) = '1' then
                    t30_k(p) <= (others => '1');
                else
                    t30_k(p) <= unsigned(v_g(15 downto 11));
                end if;
                t30_f(p) <= unsigned(v_g(10 downto 0));
                v_n18 := -v_g;
                if v_g(17) = '0' then                                     -- on a petal: up to the next whorl's edge
                    v_u12 := to_unsigned(2048, 12) - resize(unsigned(v_g(10 downto 0)), 12);
                    t30_aa(p) <= "00" & v_u12(11 downto 2);
                elsif v_n18(17 downto 14) /= "0000" then                  -- outside the outermost: up to its edge
                    t30_aa(p) <= (others => '1');
                else
                    t30_aa(p) <= unsigned(v_n18(13 downto 2));
                end if;
                t30_dq(p)   <= t29_dq(p);
                t30_code(p) <= unsigned(t29_w3(p)(15 downto 11));
                t30_nt(p)   <= unsigned(t29_w3(p)(10 downto 5));
                t30_ds(p)   <= unsigned(t29_w3(p)(4 downto 0));
                if t29_w3(p)(10 downto 5) = "100000" then
                    t30_fk(p) <= '1';
                else
                    t30_fk(p) <= '0';
                end if;
            end loop;
            -- t31: how far the next whorl's tips' circle is (too far out: no shade from it); beside a round end the nearest
            -- edge is half as far down again; in a gap the height above the petals' widest; how far the pixel is below
            -- this petal's own tip (whorls x 512)
            for p in 0 to 1 loop
                if t30_aa(p)(11 downto 10) /= "00" then
                    v_aa := (others => '1');
                else
                    v_aa := t30_aa(p)(9 downto 0);
                end if;
                t31_aa(p) <= v_aa;
                v_d13 := signed(resize(t30_aa(p), 13)) - signed(resize(t30_dq(p), 13));
                if v_d13(12) = '0' and v_d13(11 downto 10) /= "00" then
                    t31_far(p) <= '1';
                else
                    t31_far(p) <= '0';
                end if;
                if t30_fk(p) = '1' then
                    v_h13 := v_d13;
                else
                    v_h13 := v_d13 + signed(resize(t30_dq(p)(11 downto 1), 13));
                end if;
                if v_h13 > 1023 then
                    t31_e2(p) <= to_signed(1023, 11);
                elsif v_h13 < -1024 then
                    t31_e2(p) <= to_signed(-1024, 11);
                else
                    t31_e2(p) <= v_h13(10 downto 0);
                end if;
                v_c13 := signed(resize(t30_aa(p), 13)) - signed(resize(q_capw(13 downto 2), 13));
                if v_c13(12) = '1' then
                    t31_hg(p) <= (others => '0');
                elsif v_c13(11 downto 10) /= "00" then
                    t31_hg(p) <= (others => '1');
                else
                    t31_hg(p) <= unsigned(v_c13(9 downto 0));
                end if;
                v_w13 := resize(t30_f(p)(10 downto 2), 13) + resize(t30_dq(p), 13);
                if v_w13(12 downto 11) /= "00" then
                    t31_wq(p) <= (others => '1');
                else
                    t31_wq(p) <= v_w13(10 downto 0);
                end if;
                t31_cv(p)   <= t30_cv(p);
                t31_k(p)    <= t30_k(p);
                t31_f(p)    <= t30_f(p);
                t31_code(p) <= t30_code(p);
                t31_nt(p)   <= t30_nt(p);
                t31_ds(p)   <= t30_ds(p);
                t31_fk(p)   <= t30_fk(p);
            end loop;
            if t30_k(1) >= t30_k(0) then t31_kge <= '1'; else t31_kge <= '0'; end if;
            if t30_k(0) >= t30_k(1) then t31_kge2 <= '1'; else t31_kge2 <= '0'; end if;
            if resize(t30_k(1), 6) + 1 >= resize(t30_k(0), 6) then t31_kb1 <= '1'; else t31_kb1 <= '0'; end if;
            if t30_k(0) = 0 then t31_ka0 <= '1'; else t31_ka0 <= '0'; end if;
            -- t32: the row seen; for each row what goes into its multiplier: on a petal the edge's distance x its slant, in
            -- a gap the height above the petals' widest x the room that gives (and there the room beside is added now)
            v_vb  := t31_cv(1) and (not t31_cv(0) or t31_kge);
            v_cov := t31_cv(0) or t31_cv(1);
            t32_vb    <= v_vb;
            p_cov(32) <= v_cov;
            t32_gt(0) <= not v_cov or not v_vb or (t31_cv(0) and t31_kge2);
            t32_gt(1) <= not v_cov or v_vb or (t31_cv(1) and t31_kb1) or (not t31_cv(1) and t31_ka0);
            if v_vb = '1' then
                v_kv      := t31_k(1);
                t32_fv    <= t31_f(1);
                v_cdv     := t31_code(1);
                t32_ntv   <= signed(t31_nt(1));
                t32_dsv   <= t31_ds(1);
                t32_fkv   <= t31_fk(1);
                t32_wqv   <= t31_wq(1);
                v_cvo     := t31_cv(0);
            else
                v_kv      := t31_k(0);
                t32_fv    <= t31_f(0);
                v_cdv     := t31_code(0);
                t32_ntv   <= signed(t31_nt(0));
                t32_dsv   <= t31_ds(0);
                t32_fkv   <= t31_fk(0);
                t32_wqv   <= t31_wq(0);
                v_cvo     := t31_cv(1);
            end if;
            if t31_fk(0) = '1' and v_vb = '0' then
                t32_ntv <= (others => '0');
            elsif t31_fk(1) = '1' and v_vb = '1' then
                t32_ntv <= (others => '0');
            end if;
            t32_csv <= f_cs4(v_cdv);
            if v_cov = '0' then
                t32_pm <= (others => '0');
            elsif v_kv >= 6 then
                t32_pm <= to_unsigned(12, 4);
            else
                t32_pm <= v_kv(2 downto 0) & v_vb;
            end if;
            p_gnd(32) <= not p_h(31) and not v_cvo and not (v_kv(4) or v_kv(3) or v_kv(2) or v_kv(1) or v_kv(0));
            for p in 0 to 1 loop
                if p = 0 then
                    v_kf := q_kfa;
                else
                    v_kf := q_kfb;
                end if;
                v_sd := t31_code(p) & t31_ds(p);
                if t31_e2(p)(10) = '1' then
                    v_ep := (others => '0');
                else
                    v_ep := unsigned(t31_e2(p)(9 downto 0));
                end if;
                v_u12 := resize(v_sd, 12) + resize(v_ep, 12);
                if t31_fk(p) = '1' then
                    t32_oa(p) <= t31_hg(p);
                    t32_ob(p) <= v_kf(7 downto 4);
                    t32_e2(p) <= signed(v_u12);
                else
                    t32_oa(p) <= t31_aa(p);
                    t32_ob(p) <= f_cs4(t31_code(p));
                    t32_e2(p) <= resize(t31_e2(p), 12);
                end if;
                t32_fk(p)  <= t31_fk(p);
                t32_far(p) <= t31_far(p);
            end loop;

            ---------------------------------------------------------------- t33 .. t38: the shade from the nearer of the two
            -- rows' next whorls
            for p in 0 to 1 loop
                t33_pp(p)  <= f_mulu(t32_oa(p), t32_ob(p));
                t33_e2(p)  <= t32_e2(p);
                t33_fk(p)  <= t32_fk(p);
                t33_far(p) <= t32_far(p);
            end loop;
            t33_gt <= t32_gt;
            v_q15  := f_mulu(t32_fv, t32_csv);                            -- how far inside this petal's own edge
            t33_tq <= v_q15(14 downto 4);
            -- the place along the petal, in steps of 1/32 whorl from its tip (dithered); each whorl further in is two
            -- steps further along its colours
            v_by  := f_bay(b_yy, b_x32);
            v_s12 := resize(t32_wqv, 12) + resize(v_by, 12);
            v_q9  := resize(v_s12(11 downto 4), 9) + resize(t32_pm & '0', 9);
            if v_q9(8 downto 7) /= "00" then
                p_v7(33) <= (others => '1');
            else
                p_v7(33) <= v_q9(6 downto 0);
            end if;
            p_v7(34) <= p_v7(33);
            p_v7(35) <= p_v7(34);
            t33_ntv  <= t32_ntv;
            t33_dsv  <= t32_dsv;
            t33_fkv  <= t32_fkv;
            -- t34: each row's edge above: how near (0 = right under it)
            for p in 0 to 1 loop
                v_pr  := t33_pp(p)(13 downto 4);
                v_p13 := resize(unsigned(t33_e2(p)(10 downto 0)), 13) + resize(v_pr, 13);
                if t33_fk(p) = '1' then
                    if v_p13(12 downto 10) /= "000" then
                        t34_e(p) <= (others => '1');
                    else
                        t34_e(p) <= v_p13(9 downto 0);
                    end if;
                elsif t33_e2(p) > signed(resize(v_pr, 12)) then
                    t34_e(p) <= unsigned(t33_e2(p)(9 downto 0));
                else
                    t34_e(p) <= v_pr;
                end if;
                t34_ok(p) <= t33_gt(p) and not t33_far(p);
            end loop;
            t34_tq    <= t33_tq;
            t34_hd    <= unsigned(q_r2(15 downto 8));
            t34_dome  <= signed(q_r2(7 downto 1));
            p_cen(34) <= q_r2(0);
            t34_ntv <= t33_ntv;
            t34_dsv <= t33_dsv;
            t34_fkv <= t33_fkv;
            -- t35: the nearer edge
            if t34_ok(0) = '1' and (t34_ok(1) = '0' or t34_e(0) < t34_e(1)) then
                t35_em <= t34_e(0);
            elsif t34_ok(1) = '1' then
                t35_em <= t34_e(1);
            else
                t35_em <= (others => '1');
            end if;
            t35_none <= not (t34_ok(0) or t34_ok(1));
            if p_cov(34) = '0' then
                t35_gs <= q_gg;
            elsif p_h(34) = '1' then
                t35_gs <= to_unsigned(90, 8);
            else
                t35_gs <= q_gs;
            end if;
            if p_h(34) = '1' then
                t35_t8 <= t34_hd;
            elsif t34_tq(10 downto 8) /= "000" then
                t35_t8 <= (others => '1');
            else
                t35_t8 <= t34_tq(7 downto 0);
            end if;
            t35_ex   <= unsigned(q_r3(15 downto 12));
            t35_mant <= unsigned(q_r3(11 downto 9));
            t35_ang  <= unsigned(q_r3(8 downto 0));
            t35_hd   <= t34_hd;
            t35_dome <= t34_dome;
            t35_ntv  <= t34_ntv;
            t35_dsv  <= t34_dsv;
            t35_fkv  <= t34_fkv;
            -- t36: x how deep the shade is here; the petal's curl: up at the tip, down into the throat
            t36_el   <= f_mulu(t35_em, t35_gs(3 downto 0));
            t36_eh   <= f_mulu(t35_em, t35_gs(7 downto 4));
            t36_none <= t35_none;
            t36_tm   <= shift_left(resize(t35_t8, 12), 3) + resize(f_mulu(t35_t8, t35_mant), 12);
            v_c12b := resize(p_v7(35), 12) + shift_left(resize(p_v7(35), 12), 4);
            v_cu8  := to_signed(15, 8) - signed(resize(v_c12b(11 downto 5), 8));
            if v_cu8 < -19 then
                t36_curl <= to_signed(-19, 6);
            else
                t36_curl <= v_cu8(5 downto 0);
            end if;
            t36_ex   <= t35_ex;
            t36_as   <= std_logic_vector(t35_ang(8 downto 7));
            t36_hd   <= t35_hd;
            t36_dome <= t35_dome;
            t36_ntv  <= t35_ntv;
            t36_dsv  <= t35_dsv;
            t36_fkv  <= t35_fkv;
            -- t37
            v_p18 := resize(t36_el, 18) + shift_left(resize(t36_eh, 18), 4);
            if p_cov(36) = '1' then
                v_sx := resize(v_p18(17 downto 7), 12);
            else
                v_sx := v_p18(17 downto 6);
            end if;
            if t36_none = '1' or v_sx(11 downto 8) /= "0000" then
                t37_sx <= (others => '1');
            else
                t37_sx <= v_sx(7 downto 0);
            end if;
            v_pet := p_cov(36) and not p_h(36);
            if v_pet = '1' and t36_fkv = '0' and t36_dsv /= 31 then      -- the seam beside the petal that lies on this one
                v_d1 := "00" & t36_dsv & '1';
            else
                v_d1 := (others => '1');
            end if;
            if v_pet = '1' then                                           -- the heart's edge
                v_d2 := t36_hd;
            else
                v_d2 := (others => '1');
            end if;
            if v_d1 < v_d2 then
                t37_ma <= v_d1;
            else
                t37_ma <= v_d2;
            end if;
            if p_h(36) = '1' then                                         -- the heart is a dome, a petal curls
                t37_nr <= t36_dome;
            else
                t37_nr <= resize(t36_curl, 7);
            end if;
            if p_sm(36) = '1' then
                t37_nt <= (others => '0');
            else
                t37_nt <= t36_ntv;
            end if;
            if p_cov(36) = '0' then
                p_a16(37) <= to_unsigned(16, 5);
            else
                p_a16(37) <= f_a16(t36_tm, t36_ex);
            end if;
            p_a16(38) <= p_a16(37);
            p_a16(46) <= x_a16;                                           -- (t38 -> t45 is in the ring)
            p_a16(47) <= p_a16(46);
            t37_sdm   <= unsigned(q_sn(14 downto 8));
            t37_cdm   <= unsigned(q_sn(6 downto 0));
            t37_sds   <= t36_as(1);
            t37_cds   <= t36_as(1) xor t36_as(0);

            ---------------------------------------------------------------- t38 .. t43: the shade is short towards the light
            -- and long away from it; the light on the surface
            if p_sm(37) = '1' then
                t38_s8 <= (others => '1');
            elsif t37_ma < t37_sx then
                t38_s8 <= t37_ma;
            else
                t38_s8 <= t37_sx;
            end if;
            if p_cov(37) = '1' then
                if t37_cds = '1' then
                    v_t8 := resize(t37_cdm, 8) + 1;
                    v_q7 := v_t8(7 downto 1);
                else
                    v_q7 := '0' & t37_cdm(6 downto 1);
                end if;
            else
                if t37_cds = '1' then
                    v_t8 := resize(t37_cdm, 8) + 7;
                    v_t7 := t37_cdm - resize(v_t8(7 downto 3), 7);
                    if v_t7 > 26 then
                        v_q7 := to_unsigned(26, 7);
                    else
                        v_q7 := v_t7;
                    end if;
                else
                    v_q7 := t37_cdm - resize(t37_cdm(6 downto 3), 7);
                end if;
            end if;
            if t37_cds = '1' then
                t38_dm   <= to_unsigned(64, 8) - resize(v_q7, 8);
                t38_dpos <= (others => '0');
                t38_nrs  <= -resize(t37_nr, 8);
            else
                t38_dm   <= to_unsigned(64, 8) + resize(v_q7, 8);
                t38_dpos <= v_q7;
                t38_nrs  <= resize(t37_nr, 8);
            end if;
            if t37_sds = '1' then
                t38_nts <= -resize(t37_nt, 7);
            else
                t38_nts <= resize(t37_nt, 7);
            end if;
            t38_cdm <= t37_cdm;
            t38_sdm <= t37_sdm;
            if t37_cds = '1' then                                         -- how light the white ground is under an edge here
                p_ws(38) <= "00";
            elsif t37_cdm(6) = '1' then
                p_ws(38) <= "11";
            elsif t37_cdm(5) = '1' then
                p_ws(38) <= "10";
            else
                p_ws(38) <= "01";
            end if;
            p_ws(46) <= unsigned(q_r1(13 downto 12));                     -- (t38 -> t45 is in the ring)
            p_ws(47) <= p_ws(46);
            -- t39: an edge's last pixel goes over into the shade right under that edge (on the ground that is done to the
            -- light, further on)
            if p_gnd(38) = '1' or p_a16(38)(4) = '1' then
                t39_s8 <= t38_s8;
            else
                v_p12  := f_mulu(t38_s8, p_a16(38)(3 downto 0));
                t39_s8 <= v_p12(11 downto 4);
            end if;
            t39_dm   <= t38_dm;
            t39_dpos <= t38_dpos;
            t39_c1l  <= f_mul(t38_nrs, t38_cdm(3 downto 0));
            t39_c1h  <= f_mul(t38_nrs, t38_cdm(6 downto 4));
            t39_c2l  <= f_mul(t38_nts, t38_sdm(3 downto 0));
            t39_c2h  <= f_mul(t38_nts, t38_sdm(6 downto 4));
            -- t40
            t40_ml   <= f_mulu(t39_s8, t39_dm(3 downto 0));
            t40_mh   <= f_mulu(t39_s8, t39_dm(7 downto 4));
            t40_dpos <= t39_dpos;
            t40_p1   <= resize(t39_c1l, 15) + shift_left(resize(t39_c1h, 15), 4);
            t40_p2   <= resize(t39_c2l, 15) + shift_left(resize(t39_c2h, 15), 4);
            -- t41: the shade's place in its table; the surface's tilt to the light
            v_m16  := resize(t40_ml, 16) + shift_left(resize(t40_mh, 16), 4);
            v_sh11 := resize(v_m16(15 downto 6), 11) + resize(t40_dpos, 11);
            if v_sh11(10 downto 6) /= "00000" then
                t41_sh <= (others => '1');
            else
                t41_sh <= v_sh11(5 downto 0);
            end if;
            t41_gf <= not p_cov(40);
            v_ds := resize(t40_p1, 16) + resize(t40_p2, 16);
            v_df := shift_right(v_ds, 5) + 92;
            if v_df(15) = '1' then
                t41_dif <= (others => '0');
            elsif v_df > 199 then
                t41_dif <= to_unsigned(199, 8);
            else
                t41_dif <= unsigned(v_df(7 downto 0));
            end if;
            -- t42, t43: the two tables are read, and into flip-flops
            t43_occ <= unsigned(q_oc(7 downto 0));
            t43_lv  <= unsigned(q_lt(8 downto 0));

            ---------------------------------------------------------------- t44 .. t47: light x shade; on the ground an
            -- edge's last pixel goes over into the ground's light; the colour's strength follows in 18 steps
            t44_ll  <= f_mulu(t43_lv, t43_occ(3 downto 0));
            t44_lh  <= f_mulu(t43_lv, t43_occ(7 downto 4));
            t44_occ <= t43_occ;
            v_l17   := resize(t44_ll, 17) + shift_left(resize(t44_lh, 17), 4);
            if p_cov(44) = '1' then
                t45_fin <= v_l17(16 downto 8);
            else
                t45_fin <= resize(t44_occ, 9);
            end if;
            if p_gnd(45) = '0' or x_a16(4) = '1' then
                t46_fa <= t45_fin & "0000";
            else
                t46_fa <= f_mulu(t45_fin, x_a16(3 downto 0));
            end if;
            v_fg    := t46_fa(12 downto 4);
            t47_fin <= v_fg;
            if v_fg > 288 then
                v_f9 := to_unsigned(288, 9);
            else
                v_f9 := v_fg;
            end if;
            v_by    := f_bay(b_yy2, b_x46);
            v_f10   := resize(v_f9, 10) + resize(v_by, 10);
            t47_fc  <= v_f10(8 downto 4);

            ---------------------------------------------------------------- t42 .. t47: the colour along the petal, the
            -- camera's. From here on a pixel carries one colour difference: Cb on the even pixels, Cr on the odd ones.
            t42_cy    <= unsigned(q_cm0(9 downto 0));
            p_hs(42)  <= q_cm0(10);
            p_vs(42)  <= q_cm0(11);
            t42_cu    <= signed(q_cm1(15 downto 8));
            t42_cv    <= signed(q_cm1(7 downto 0));
            -- t43: light from black to white as 0 .. 1023
            if t42_cy < 64 then
                t43_c0 <= (others => '0');
            elsif t42_cy > 940 then
                t43_c0 <= to_unsigned(876, 10);
            else
                t43_c0 <= t42_cy - 64;
            end if;
            if b_p42 = '1' then
                t43_cs <= t42_cv;
            else
                t43_cs <= t42_cu;
            end if;
            -- t44: the petal's colour (the heart's, the ground's) is there
            v_c12 := resize(t43_c0, 12) + resize(t43_c0(9 downto 2), 12);
            if v_c12(11 downto 10) /= "00" then
                t44_cyi <= (others => '1');
            else
                t44_cyi <= v_c12(9 downto 0);
            end if;
            t44_cs <= t43_cs;
            if p_cov(43) = '0' then
                t44_yb <= (others => q_bg);
                t44_cb <= (others => '0');
            elsif p_h(43) = '1' then
                t44_yb <= q_hy;
                if b_p43 = '1' then
                    t44_cb <= q_hv;
                else
                    t44_cb <= q_hu;
                end if;
            else
                t44_yb <= unsigned(q_vy(15 downto 6));
                if b_p43 = '1' then
                    t44_cb <= signed(q_vc(7 downto 0));
                else
                    t44_cb <= signed(q_vc(15 downto 8));
                end if;
            end if;
            -- t45 .. t47: towards the camera's colour by its share (0 .. 32)
            if p_cov(44) = '1' then
                t45_dy <= signed(resize(t44_cyi, 11)) - signed(resize(t44_yb, 11));
                t45_dc <= resize(t44_cs, 9) - resize(t44_cb, 9);
            else
                t45_dy <= (others => '0');
                t45_dc <= (others => '0');
            end if;
            t45_yb <= t44_yb;
            t45_cb <= t44_cb;
            v_cg := q_cg(6 downto 1);
            if v_cg(5) = '1' then
                t46_py <= shift_left(resize(t45_dy, 16), 5);
                t46_pc <= shift_left(resize(t45_dc, 14), 5);
            else
                t46_py <= f_mul(t45_dy, v_cg(4 downto 0));
                t46_pc <= f_mul(t45_dc, v_cg(4 downto 0));
            end if;
            t46_yb <= t45_yb;
            t46_cb <= t45_cb;
            v_y12  := signed(resize(t46_yb, 12)) + resize(t46_py(15 downto 5), 12);
            t47_yb <= unsigned(v_y12(9 downto 0));
            v_c10  := resize(t46_cb, 10) + resize(t46_pc(13 downto 5), 10);
            t47_cb <= v_c10(7 downto 0);

            ---------------------------------------------------------------- t48 .. t51: the colour in that light
            t48_yl <= f_mulu(t47_yb, t47_fin(4 downto 0));
            t48_yh <= f_mulu(t47_yb, t47_fin(8 downto 5));
            t48_pc <= f_mul(t47_cb, t47_fc);
            -- under the lowest petal's edge the white ground shows through: what is left of the pixel x 36, 40, 56 or 64
            v_b5  := to_unsigned(16, 5) - p_a16(47);
            case p_ws(47) is
                when "00"   => v_g11 := shift_left(resize(v_b5, 11), 2);
                when "01"   => v_g11 := shift_left(resize(v_b5, 11), 3);
                when "10"   => v_g11 := shift_left(resize(v_b5, 11), 4);
                when others => v_g11 := shift_left(resize(v_b5, 11), 5);
            end case;
            if p_ws(47) = "10" then
                v_m11 := shift_left(resize(v_b5, 11), 3);
            else
                v_m11 := (others => '0');
            end if;
            t48_g <= shift_left(resize(v_b5, 11), 5) + v_g11 + v_m11;
            -- t49
            v_y19  := resize(t48_yl, 19) + shift_left(resize(t48_yh, 19), 5);
            if p_gnd(48) = '1' and q_bg = '1' then
                v_y12u := resize(v_y19(18 downto 8), 12) + resize(t48_g, 12);
            else
                v_y12u := resize(v_y19(18 downto 8), 12);
            end if;
            if v_y12u(11 downto 10) /= "00" then
                t49_y <= (others => '1');
            else
                t49_y <= v_y12u(9 downto 0);
            end if;
            v_c11s := t48_pc(12 downto 2);
            if v_c11s > 511 then
                t49_c <= to_signed(511, 10);
            elsif v_c11s < -511 then
                t49_c <= to_signed(-511, 10);
            else
                t49_c <= v_c11s(9 downto 0);
            end if;
            -- t50, t51: the very middle is one dot of the heart's colour. A pixel's own colour difference is kept for the
            -- next pixel too, and the light waits one stage, so that each pixel has its own difference and its right-hand
            -- neighbour's (the line's last pixel: its left-hand neighbour's).
            if p_cen(49) = '1' then
                t50_y <= q_cy5;
                if b_p49 = '1' then
                    v_c10 := q_cv5;
                else
                    v_c10 := q_cu5;
                end if;
            else
                t50_y <= t49_y;
                v_c10 := t49_c;
            end if;
            if p_av(49) = '1' then
                if b_p49 = '1' then
                    s_ev <= v_c10;
                else
                    s_eu <= v_c10;
                end if;
            end if;
            s_ey <= t50_y;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The once-a-field processor (Anthesis's, with a 9-bit index register, a file of numbers for the pixel path and a "done").
    -- It starts at a field's start if it has finished the last field's work; if it has not (a field shorter than its run)
    -- it goes on and starts at the next. Should it never finish, the third field start begins it anew.
    ---------------------------------------------------------------------------
    p_rpm : process(clk)
    begin
        if rising_edge(clk) then
            if c_we = '1' then
                r_pd(to_integer(c_ad)) <= std_logic_vector(c_a(15 downto 0));
            end if;
            s_pmq <= r_pd(to_integer(c_ad));
            s_pgq <= r_pm(to_integer(c_pc));
            s_kyq <= r_ky(to_integer(unsigned(c_xr)));
        end if;
    end process;

    c_ad(8 downto 5) <= unsigned(c_ir(8 downto 5));
    c_ad(4 downto 2) <= unsigned(c_ir(4 downto 2) or (c_xr(4 downto 2) and (4 downto 2 => c_ir(11) and c_ir(10))));
    c_ad(1) <= c_ir(1) or (c_ir(11) and c_xr(1));
    c_ad(0) <= c_ir(0) or (c_ir(10) and c_xr(0));
    c_ng    <= c_ir(13) and not c_ir(15) and not c_ir(14);                -- sub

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
                when 10     => c_in <= s_sw(0) & "000000000000000";
                when 11     => c_in <= s_sw(1) & "000000000000000";
                when 12     => c_in <= s_sw(2) & "000000000000000";
                when 13     => c_in <= s_kyq;
                when 14     => c_in <= s_sw(3) & "000000000000000";
                when others => c_in <= s_sw(4) & "000000000000000";
            end case;

            c_we <= '0';
            c_ow <= '0';
            c_ex <= '0';
            if s_fld = '1' and (c_on = '0' or c_wd = 2) then
                c_on  <= '1';
                c_ph  <= "00";
                c_pc  <= (others => '0');
                c_cnt <= (others => '0');
                c_mu  <= '0';
                c_ir  <= (others => '0');
                c_wd  <= "00";
            else
                if s_fld = '1' then
                    c_wd <= c_wd + 1;
                end if;
                if c_on = '1' then
                    case to_integer(c_ph) is
                        when 0 =>
                            if c_cnt = 0 then
                                c_ph <= "01";
                            else
                                c_cnt <= c_cnt - 1;
                            end if;
                        when 1 =>
                            c_ph <= "10";
                            c_ir <= s_pgq;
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
                if w_fin = '1' then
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

    -- what it hands out (.out)
    w_x    <= c_ow and c_ir(8) and c_ir(4);
    w_rg   <= c_ow and c_ir(8) and c_ir(3);
    w_flip <= c_ow and c_ir(8) and c_ir(2);
    w_fin  <= c_ow and c_ir(8) and c_ir(1);
    w_t0   <= c_ow and c_ir(7) and c_ir(4);
    w_t1   <= c_ow and c_ir(7) and c_ir(3);
    w_t2   <= c_ow and c_ir(7) and c_ir(2);
    w_t2f  <= c_ow and c_ir(7) and c_ir(1);
    w_q5   <= c_ow and c_ir(7) and c_ir(0);
    w_q8   <= c_ow and c_ir(6) and c_ir(4);
    w_v0   <= c_ow and c_ir(6) and c_ir(3);
    w_v1   <= c_ow and c_ir(6) and c_ir(2);

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if w_x = '1' then c_xr <= std_logic_vector(c_a(8 downto 0)); end if;
            if w_q5 = '1' then c_q5 <= std_logic_vector(c_a(4 downto 0)); end if;
            if w_q8 = '1' then c_q8 <= std_logic_vector(c_a(7 downto 0)); end if;
            if w_flip = '1' then s_bank <= not s_bank; end if;
            if w_rg = '1' then
                case to_integer(unsigned(c_xr(4 downto 0))) is
                    when 0      => q_lout <= unsigned(c_a(14 downto 0));
                    when 1      => q_lh   <= unsigned(c_a(14 downto 0));
                    when 2      => q_invs <= unsigned(c_a(13 downto 0));
                    when 4      => q_stg  <= unsigned(c_a(1 downto 0));
                    when 6      => q_rot  <= unsigned(c_a(15 downto 2));
                    when 7      => q_offb <= unsigned(c_a(14 downto 0));
                    when 8      => q_offg <= unsigned(c_a(10 downto 0));
                    when 10     => q_gs   <= unsigned(c_a(7 downto 0));
                    when 11     => q_gg   <= unsigned(c_a(7 downto 0));
                    when 15     => q_la   <= unsigned(c_a(15 downto 7));
                    when 16     => q_cg   <= unsigned(c_a(6 downto 0));
                    when 17     => q_hy   <= unsigned(c_a(9 downto 0));
                    when 18     => q_hu   <= c_a(7 downto 0);
                    when 19     => q_hv   <= c_a(7 downto 0);
                    when 20     => q_bg   <= c_a(0);
                    when 21     => q_lpp  <= c_a(14 downto 0);
                    when 22     => q_capw <= unsigned(c_a(13 downto 0));
                    when 23     => q_kfa  <= unsigned(c_a(7 downto 0));
                    when 24     => q_kfb  <= unsigned(c_a(7 downto 0));
                    when 25     => q_cy5  <= unsigned(c_a(9 downto 0));
                    when 26     => q_cu5  <= c_a(9 downto 0);
                    when 27     => q_cv5  <= c_a(9 downto 0);
                    when others => null;
                end case;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Output: luma x 11/16 of the range (white 767), [1 2 1] / 4 on light and colour, black / neutral outside the line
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
            if p_av(C_E + 3) = '1' then
                s_out.y <= std_logic_vector(s_oyf + 64);
                s_out.u <= (not s_ovf(9)) & std_logic_vector(s_ovf(8 downto 0));
                s_out.v <= (not s_ouf(9)) & std_logic_vector(s_ouf(8 downto 0));
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= p_av(C_E + 3);
            s_out.field_n <= s1_fn;
            s_out.vsync_n <= p_vs(C_E + 3);
            s_out.hsync_n <= p_hs(C_E + 3);
        end if;
    end process;

    data_out <= s_out;

end architecture;
