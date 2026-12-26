-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Sheer
-- Author:              czartroniks
--
-- Every scan line is a sheet of coloured light, and brightness is depth. Turned away from you the sheet slides
-- sideways by its depth: where it bunches it glows, where it stretches it thins, where it folds back the layers add.
--
-- A line, by itself: depth h = the light, smoothed (K1), less one half. A sample (2 pixels) goes to
--   X = x + h x slide (P12) + pleat (K2) x sin(3 turns of h + phase)
-- and its light is spread from its own X to the next sample's: + light / width where it begins, - where it ends,
-- added into bins (one RAM word a bin). A running sum along the line is the light of all layers; then 1 - exp(-z),
-- with the colour sums scaled by the same curve. One line is added up while the one before it is shown and cleared.
--
--   p_tid, p_gavid, p_in, p_rrs, p_osc, p_lvl, p_srv, p_mu, p_out   the round 24 base: timing, input, Osc, level, output
--   p_ctl     once a field: the knobs' glide and everything worked out from them
--   p_time    the line engine's clock and counters
--   p_pre     light and colour into the ring that delays them as long as the depth is smoothed
--   p_dep     depth: two smoothing steps across, two down the screen
--   p_shift   slide and pleat of a group (4 pixels): one 15 x 6 multiplier, four products
--   p_wid     each sample's left end and width (quadratic spline), gain / width
--   p_load    its light and colour (the picture's, or a colour set's by depth), Paper, x gain / width
--   p_dl      light deposits, two a sample      p_dc   colour deposits, one a joint, Cb and Cr turn about
--   p_show    the line on show: running sums, the curve, colour, Paper
--
-- "@N" = N clocks after pixel 0 is in s_l (t10). "tN" = N clocks after data_in carried the pixel.
-- C_E = s_ey, s_eu, s_ev; C_E + 4 = data_out. The picture is one line late.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture sheer of program_top is

    constant C_E   : natural := 20;            -- the engine's last stage
    constant C_LAT : natural := C_E + 4;       -- data_in -> data_out, must be a multiple of 4 (TOML: processing_delay_clks)
    constant C_SAT : natural := 54;            -- colour gain in 1/32 (54 = 1.7)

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

    -- a held knob follows once it is 4 or more counts away
    function f_move(k, h : unsigned(9 downto 0)) return boolean is
        variable d : signed(10 downto 0);
    begin
        d := signed(resize(k, 11)) - signed(resize(h, 11));
        return not (d(10 downto 2) = "000000000" or d(10 downto 2) = "111111111");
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

    -- a positive number as signed
    function f_s(a : unsigned) return signed is
    begin
        return signed(resize(a, a'length + 1));
    end function;

    -- a + b + c
    function f_adc(a, b : signed; c : std_logic) return signed is
        variable r : signed(a'length downto 0);
    begin
        r := signed(std_logic_vector(a) & '1') + signed(std_logic_vector(resize(b, a'length)) & c);
        return r(a'length downto 1);
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r16  is array (0 to 255)  of std_logic_vector(15 downto 0);

    constant C_SIN : t_r16 := (
        x"0003", x"0192", x"0195", x"0192", x"0327", x"0191", x"04B8", x"0191",
        x"0649", x"0190", x"07D9", x"018E", x"0967", x"018D", x"0AF4", x"018B",
        x"0C7F", x"018A", x"0E09", x"0187", x"0F90", x"0185", x"1115", x"0182",
        x"1297", x"017F", x"1416", x"017C", x"1592", x"0179", x"170B", x"0175",
        x"1880", x"0172", x"19F2", x"016D", x"1B5F", x"016A", x"1CC9", x"0165",
        x"1E2E", x"0160", x"1F8E", x"015B", x"20E9", x"0157", x"2240", x"0151",
        x"2391", x"014B", x"24DC", x"0146", x"2622", x"0140", x"2762", x"013A",
        x"289C", x"0133", x"29CF", x"012D", x"2AFC", x"0127", x"2C23", x"0120",
        x"2D43", x"0119", x"2E5C", x"0111", x"2F6D", x"010A", x"3077", x"0103",
        x"317A", x"00FB", x"3275", x"00F4", x"3369", x"00EB", x"3454", x"00E4",
        x"3538", x"00DB", x"3613", x"00D3", x"36E6", x"00CA", x"37B0", x"00C2",
        x"3872", x"00B9", x"392B", x"00B0", x"39DB", x"00A8", x"3A83", x"009E",
        x"3B21", x"0095", x"3BB6", x"008C", x"3C42", x"0083", x"3CC5", x"0079",
        x"3D3E", x"0070", x"3DAE", x"0067", x"3E15", x"005D", x"3E72", x"0053",
        x"3EC5", x"0049", x"3F0E", x"0040", x"3F4E", x"0036", x"3F84", x"002C",
        x"3FB0", x"0023", x"3FD3", x"0018", x"3FEB", x"000F", x"3FFA", x"0005",
        x"0000", x"0000", x"0000", x"0000", x"0017", x"0017", x"0017", x"0017",
        x"0000", x"0000", x"0000", x"0000", x"001E", x"001E", x"001E", x"001E",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0006", x"0006", x"0006", x"0006", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"04D9", x"033B", x"026D", x"026D", x"0000", x"0000", x"0000", x"0000",
        x"0154", x"00E3", x"00AA", x"00AA", x"0024", x"0024", x"0024", x"0024",
        x"0000", x"0000", x"0000", x"0000", x"006D", x"0049", x"0037", x"0037",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"00F0", x"00A0", x"0080", x"006B",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000");

    constant C_REC : t_r16 := (
        x"0400", x"03E9", x"03DA", x"03CB", x"03BD", x"03AF", x"03A2", x"0395",
        x"0388", x"037C", x"0370", x"0364", x"0359", x"034E", x"0343", x"0338",
        x"032E", x"0324", x"031A", x"0311", x"0308", x"02FF", x"02F6", x"02ED",
        x"02E5", x"02DC", x"02D4", x"02CC", x"02C4", x"02BD", x"02B6", x"02AE",
        x"02A7", x"02A0", x"0299", x"0293", x"028C", x"0286", x"027F", x"0279",
        x"0273", x"026D", x"0267", x"0262", x"025C", x"0257", x"0251", x"024C",
        x"0247", x"0241", x"023C", x"0237", x"0233", x"022E", x"0229", x"0224",
        x"0220", x"021B", x"0217", x"0213", x"020E", x"020A", x"0206", x"0202",
        x"01FC", x"01F4", x"01ED", x"01E5", x"01DE", x"01D7", x"01D1", x"01CA",
        x"01C4", x"01BE", x"01B8", x"01B2", x"01AC", x"01A7", x"01A1", x"019C",
        x"0197", x"0192", x"018D", x"0188", x"0184", x"017F", x"017B", x"0176",
        x"0172", x"016E", x"016A", x"0166", x"0162", x"015E", x"015B", x"0157",
        x"0154", x"0150", x"014D", x"0149", x"0146", x"0143", x"0140", x"013D",
        x"013A", x"0137", x"0134", x"0131", x"012E", x"012B", x"0129", x"0126",
        x"0123", x"0121", x"011E", x"011C", x"0119", x"0117", x"0115", x"0112",
        x"0110", x"010E", x"010B", x"0109", x"0107", x"0105", x"0103", x"0101",
        x"07FF", x"07A4", x"076C", x"0736", x"0704", x"06D4", x"06A6", x"067B",
        x"0652", x"062B", x"0606", x"05E3", x"05C1", x"05A0", x"0581", x"0564",
        x"0547", x"052C", x"0512", x"04F9", x"04E0", x"04C9", x"04B2", x"049D",
        x"0488", x"0474", x"0460", x"044D", x"043B", x"042A", x"0419", x"0408",
        x"00FC", x"00F5", x"00ED", x"00E7", x"00E0", x"00DA", x"00D5", x"00CF",
        x"00CA", x"00C5", x"00C1", x"00BC", x"00B8", x"00B4", x"00B0", x"00AC",
        x"00A9", x"00A5", x"00A2", x"009F", x"009C", x"0099", x"0096", x"0094",
        x"0091", x"008E", x"008C", x"008A", x"0087", x"0085", x"0083", x"0081",
        x"007E", x"007A", x"0077", x"0073", x"0070", x"006D", x"006A", x"0068",
        x"0065", x"0063", x"0060", x"005E", x"005C", x"005A", x"0058", x"0056",
        x"0054", x"0053", x"0051", x"0050", x"004E", x"004D", x"004B", x"004A",
        x"0048", x"0047", x"0046", x"0045", x"0044", x"0043", x"0042", x"0041",
        x"003E", x"003B", x"0037", x"0035", x"0032", x"0030", x"002E", x"002C",
        x"002A", x"0028", x"0027", x"0025", x"0024", x"0023", x"0022", x"0021",
        x"001E", x"001B", x"0018", x"0016", x"0014", x"0013", x"0012", x"0011",
        x"0040", x"0015", x"000D", x"0009", x"0007", x"0006", x"0005", x"0004");

    constant C_CUR : t_r16 := (
        x"FF3F", x"FB5F", x"F77E", x"F3BE", x"EFFD", x"EC5D", x"E8BC", x"E53B",
        x"E1DB", x"DE7A", x"DB3A", x"D7F9", x"D4D9", x"D1B8", x"CEB8", x"CBB7",
        x"C8D7", x"C5F6", x"C336", x"C075", x"BDD5", x"BB35", x"B894", x"B614",
        x"B394", x"B113", x"AEB2", x"AC73", x"AA12", x"A7D2", x"A591", x"A371",
        x"A151", x"9F30", x"9D30", x"9B30", x"992F", x"9750", x"954E", x"938F",
        x"91AF", x"8FCE", x"8E0D", x"8C6E", x"8AAD", x"890E", x"874C", x"85CD",
        x"842D", x"828C", x"810C", x"7F8C", x"7E0B", x"7CAB", x"7B4C", x"79CB",
        x"786A", x"772B", x"75CA", x"748B", x"732A", x"71EA", x"70A9", x"6F8A",
        x"6E49", x"6D2A", x"6BE9", x"6AC9", x"69A8", x"68A9", x"6788", x"6689",
        x"6568", x"6468", x"6368", x"6268", x"6168", x"6067", x"5F88", x"5E87",
        x"5DA7", x"5CC7", x"5BE7", x"5B07", x"5A27", x"5947", x"5866", x"57A7",
        x"56C6", x"5606", x"5546", x"5487", x"53A5", x"5306", x"5246", x"5186",
        x"50C6", x"5005", x"4F66", x"4EA5", x"4E05", x"4D66", x"4CA5", x"4C05",
        x"4B65", x"4AC5", x"4A25", x"4984", x"4905", x"4865", x"47C4", x"4745",
        x"46A4", x"4625", x"4584", x"4504", x"4485", x"43E4", x"4364", x"42E4",
        x"4264", x"41E4", x"4164", x"40E4", x"4063", x"4004", x"3F84", x"3F04",
        x"3E83", x"3E24", x"3DA3", x"3D44", x"3CC3", x"3C63", x"3C04", x"3B83",
        x"3B23", x"3AC4", x"3A43", x"39E3", x"3983", x"3923", x"38C3", x"3863",
        x"3803", x"37A3", x"3743", x"36E3", x"3682", x"3643", x"35E3", x"3583",
        x"3522", x"34E3", x"3482", x"3443", x"33E3", x"3382", x"3343", x"32E2",
        x"32A2", x"3263", x"3202", x"31C3", x"3162", x"3122", x"30E3", x"3082",
        x"3042", x"3002", x"2FC2", x"2F83", x"2F22", x"2EE2", x"2EA2", x"2E62",
        x"2E22", x"2DE2", x"2DA2", x"2D62", x"2D22", x"2CE2", x"2CA2", x"2C62",
        x"2C22", x"2BE1", x"2BC2", x"2B82", x"2B42", x"2B02", x"2AC1", x"2AA2",
        x"2A62", x"2A22", x"29E1", x"29C2", x"2982", x"2941", x"2922", x"28E2",
        x"28A1", x"2882", x"2841", x"2822", x"27E1", x"27C2", x"2782", x"2741",
        x"2722", x"26E1", x"26C1", x"26A2", x"2661", x"2642", x"2601", x"25E2",
        x"25A1", x"2581", x"2562", x"2521", x"2501", x"24E2", x"24A1", x"2481",
        x"2462", x"2421", x"2401", x"23E1", x"23C2", x"2381", x"2361", x"2341",
        x"2321", x"2302", x"22C1", x"22A1", x"2281", x"2261", x"2241", x"2222",
        x"21E1", x"21C1", x"21A1", x"2181", x"2161", x"2141", x"2121", x"2101",
        x"20E1", x"20C1", x"20A1", x"2081", x"2062", x"2021", x"2001", x"1FE1");

    constant C_PAL : t_r16 := (
        x"497C", x"517B", x"595B", x"613A", x"6D39", x"7518", x"7D18", x"84F7",
        x"8CD6", x"94D5", x"9CB5", x"A4B5", x"A896", x"B077", x"B878", x"BC59",
        x"C45A", x"C83B", x"D01C", x"D81D", x"DFFE", x"E7DF", x"E3C0", x"DBA0",
        x"D3A1", x"CF82", x"C763", x"C363", x"BB44", x"B745", x"AF26", x"AB26",
        x"A307", x"9F08", x"9728", x"9349", x"8B69", x"876A", x"7F8A", x"7BAB",
        x"73CB", x"6FEB", x"6C0B", x"6C2A", x"6C4A", x"6C8A", x"6CA9", x"6CC9",
        x"3C46", x"4027", x"4027", x"4407", x"4808", x"4808", x"4FE8", x"53E9",
        x"57C9", x"57C9", x"5BCA", x"5FAA", x"5FAA", x"638B", x"678B", x"678B",
        x"6B6C", x"6F6B", x"736B", x"774B", x"7B4A", x"7F4A", x"834A", x"874A",
        x"8B29", x"8F29", x"9329", x"9728", x"9B28", x"9F08", x"A307", x"A707",
        x"AB07", x"AF06", x"B306", x"B706", x"BB25", x"BF25", x"C325", x"C744",
        x"CF44", x"D344", x"D743", x"DB63", x"DF63", x"E362", x"E782", x"EB81",
        x"391D", x"3D1D", x"411D", x"451D", x"491C", x"4D1C", x"511C", x"551B",
        x"551B", x"591B", x"5D1B", x"611A", x"651A", x"691A", x"6D1A", x"70F9",
        x"74F9", x"74F9", x"78F8", x"7CF8", x"80F8", x"88F9", x"8CD9", x"90D9",
        x"94D9", x"9CD9", x"A0B9", x"A4B9", x"A8BA", x"B0BA", x"B49A", x"B89A",
        x"BC9A", x"C09A", x"C87A", x"CC7B", x"D07B", x"D45B", x"D45C", x"D85C",
        x"DC3D", x"E03D", x"E03E", x"E41E", x"E81F", x"EC1F", x"F3E0", x"F3E0",
        x"6038", x"6438", x"6818", x"7018", x"7418", x"7818", x"7FF8", x"83F8",
        x"87F8", x"8FD8", x"93D8", x"97D8", x"9BD8", x"9FB8", x"A3B8", x"ABB7",
        x"AF97", x"B398", x"B398", x"B779", x"B779", x"BB5A", x"BF5A", x"BF3B",
        x"C33B", x"C71C", x"C71C", x"CB1D", x"CEFD", x"CEFE", x"D2DE", x"D6DF",
        x"D6BF", x"DAA0", x"DAA0", x"DEC0", x"DEC0", x"E2E0", x"E2E0", x"E700",
        x"E720", x"EB20", x"EB40", x"EB41", x"EF61", x"EF61", x"F381", x"F381",
        x"3940", x"3D40", x"3D40", x"4141", x"4141", x"4541", x"4941", x"4942",
        x"4D42", x"4D42", x"5143", x"5543", x"5543", x"5943", x"5D44", x"5D44",
        x"6144", x"6525", x"6525", x"6925", x"6D05", x"6D06", x"70E6", x"74E6",
        x"74E6", x"78C7", x"7CC7", x"7CA7", x"80A7", x"84A8", x"8488", x"8888",
        x"8C68", x"8C69", x"9468", x"9868", x"A047", x"A447", x"AC46", x"B046",
        x"B845", x"BC25", x"C425", x"C824", x"D024", x"D423", x"DC23", x"E002",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000");


    signal r_rs  : t_r16  := (others => (others => '0'));   -- syncs alignment (13 spare bits)

    signal s_rs_q : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_rs  : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_vc   : std_logic_vector(1 downto 0) := "00";   -- lines a frame: 1080 / 720 / 576 / 480
    signal s_il   : std_logic := '0';                       -- interlaced: half the lines a field
    signal s_slow : std_logic := '0';                       -- 24 .. 30 fields a second (else 50 / 60)
    signal s_r50  : std_logic := '0';                       -- the 25 / 50 (24) family
    signal s_vstep : unsigned(2 downto 0) := "010";         -- 1080-line units a pixel, in halves
    signal s_wm1  : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_inc  : unsigned(15 downto 0) := to_unsigned(2731, 16);  -- 45 x 65536 / lines a field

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
    signal s1_u, s2_u, s3_u, s4_u : unsigned(9 downto 0) := (others => '0');
    signal s1_v, s2_v, s3_v, s4_v : unsigned(9 downto 0) := (others => '0');
    signal s1_hs, s1_vs, s1_fn, s2_hs, s2_vs, s2_fn : std_logic := '0';
    signal s_av   : std_logic_vector(C_LAT - 1 downto 5) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';                                -- field start (no avid for 1024 clocks)
    signal s_x    : unsigned(10 downto 0) := (others => '0');        -- the pixel at t5
    signal s_ln   : unsigned(10 downto 0) := (others => '0');        -- the active line, 0 at the top
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal s_fc   : unsigned(12 downto 0) := (others => '0');        -- time, 1/60 s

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

    -- level
    signal s5_y   : unsigned(9 downto 0) := (others => '0');
    signal s5_u, s5_v, s6_c : signed(9 downto 0) := (others => '0');
    signal s6_d   : signed(10 downto 0) := (others => '0');
    signal s7_pa  : signed(15 downto 0) := (others => '0');
    signal s7_pb  : signed(14 downto 0) := (others => '0');
    signal s7_ca  : signed(13 downto 0) := (others => '0');
    signal s7_cb  : signed(12 downto 0) := (others => '0');
    signal s8_p   : unsigned(18 downto 0) := (others => '0');
    signal s9_l   : unsigned(13 downto 0) := (others => '0');
    signal s8_c, s9_c : signed(9 downto 0) := (others => '0');
    signal s_l    : unsigned(9 downto 0) := (others => '0');
    signal s_u, s_v : signed(9 downto 0) := (others => '0');

    -- the 2 % / 98 % points
    signal s_lo   : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_hi   : unsigned(9 downto 0) := to_unsigned(940, 10);
    signal s_lot, s_hit : unsigned(9 downto 0) := (others => '0');
    signal s_clo, s_chi : unsigned(10 downto 0) := (others => '0');
    signal s_flo, s_fhi, s_blo, s_bhi, s_smp : std_logic := '0';
    signal s_sel  : unsigned(2 downto 0) := (others => '0');
    signal s_vpar : unsigned(1 downto 0) := "00";
    signal s_rng  : unsigned(9 downto 0) := to_unsigned(876, 10);
    signal s_g    : unsigned(8 downto 0) := to_unsigned(74, 9);      -- gain x 64, camera strength in it
    signal s_cg   : unsigned(6 downto 0) := to_unsigned(C_SAT, 7);   -- colour gain x 32, camera strength in it
    signal s_off  : unsigned(8 downto 0) := (others => '0');         -- the grey the picture fades to at K6 = 0

    -- serial multiplier / divider: a x b, or b / a
    signal m_go, m_dv, m_busy, m_ok : std_logic := '0';
    signal m_a, m_d, m_hi : unsigned(11 downto 0) := (others => '0');
    signal m_b, m_lo : unsigned(15 downto 0) := (others => '0');
    signal m_cnt  : unsigned(3 downto 0) := (others => '0');

    -- control sequence
    signal st     : unsigned(5 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_h6   : unsigned(9 downto 0) := to_unsigned(1023, 10);
    signal s_k6   : unsigned(8 downto 0) := to_unsigned(256, 9);     -- camera strength 0 .. 256
    signal s_ff   : unsigned(1 downto 0) := "00";                    -- the first fields after power-up
    signal s_fy   : unsigned(18 downto 0) := (others => '0');        -- height down the screen, 45 x 8192 a field

    ---------------------------------------------------------------------------
    -- The sheet. "@N" = valid N clocks after pixel 0 was in s_l (t10); s = a sample (2 pixels), j = a group (4 pixels)
    ---------------------------------------------------------------------------
    type t_r512 is array (0 to 511) of std_logic_vector(7 downto 0);
    signal r_ring : t_r16 := (others => (others => '0'));   -- light and colour, delayed as long as the depth
    signal r_duh, r_dul, r_dvh, r_dvl : t_r512 := (others => (others => '0'));     -- depth on the line above: first and second step down
    signal r_sin  : t_r16 := C_SIN;
    signal r_rec  : t_r16 := C_REC;
    signal r_cur  : t_r16 := C_CUR;
    signal r_pal  : t_r16 := C_PAL;
    -- the two lines' sums: light in even / odd bins, colour (Cb and Cr by address) in even / odd bins
    signal r_e0h, r_e0l, r_o0h, r_o0l, r_e1h, r_e1l, r_o1h, r_o1l : t_r512 := (others => (others => '0'));
    signal r_f0h, r_f0l, r_p0h, r_p0l, r_f1h, r_f1l, r_p1h, r_p1l : t_r512 := (others => (others => '0'));
    attribute no_rw_check of r_pal : signal is true;
    attribute no_rw_check of r_ring : signal is true;
    attribute no_rw_check of r_duh : signal is true;
    attribute no_rw_check of r_dul : signal is true;
    attribute no_rw_check of r_dvh : signal is true;
    attribute no_rw_check of r_dvl : signal is true;
    attribute no_rw_check of r_e0h : signal is true;
    attribute no_rw_check of r_e0l : signal is true;
    attribute no_rw_check of r_o0h : signal is true;
    attribute no_rw_check of r_o0l : signal is true;
    attribute no_rw_check of r_e1h : signal is true;
    attribute no_rw_check of r_e1l : signal is true;
    attribute no_rw_check of r_o1h : signal is true;
    attribute no_rw_check of r_o1l : signal is true;
    attribute no_rw_check of r_f0h : signal is true;
    attribute no_rw_check of r_f0l : signal is true;
    attribute no_rw_check of r_p0h : signal is true;
    attribute no_rw_check of r_p0l : signal is true;
    attribute no_rw_check of r_f1h : signal is true;
    attribute no_rw_check of r_f1l : signal is true;
    attribute no_rw_check of r_p1h : signal is true;
    attribute no_rw_check of r_p1l : signal is true;
    subtype t_w is std_logic_vector(15 downto 0);
    signal q_ring, q_du, q_dv, q_sin, q_rec, q_cur, q_pal : t_w := (others => '0');
    signal q_e0, q_o0, q_e1, q_o1, q_f0, q_p0, q_f1, q_p1 : t_w := (others => '0');

    -- controls
    type t_ease is array (0 to 3) of unsigned(12 downto 0);
    signal k_e    : t_ease := (to_unsigned(4096, 13), to_unsigned(0, 13), to_unsigned(4008, 13), to_unsigned(4096, 13));   -- P12, K2, K1, K3 (10.3)
    signal k_m    : std_logic_vector(3 downto 0) := "0000";          -- under way
    signal k_i    : unsigned(1 downto 0) := "00";
    signal k_t    : unsigned(9 downto 0) := (others => '0');
    signal k_d    : signed(13 downto 0) := (others => '0');
    signal k_s    : signed(10 downto 0) := (others => '0');
    signal k_ac   : unsigned(16 downto 0) := (others => '0');        -- sway and pleat phase
    signal k_nz   : std_logic;
    signal k_2    : std_logic := '0';
    signal k_tu   : unsigned(13 downto 0) := (others => '0');
    signal k_dn   : unsigned(11 downto 0) := (others => '0');
    signal c_tab  : std_logic := '0';                                -- the sine table's upper half: constants
    signal k_pw   : unsigned(12 downto 0) := (others => '0');
    signal k_sh   : unsigned(2 downto 0) := (others => '0');
    signal c_sw   : std_logic := '0';                                -- the sine table works out the sway
    signal c_t    : unsigned(11 downto 0) := (others => '0');        -- slide at full depth, 1/8 bin
    signal c_a    : unsigned(9 downto 0) := (others => '0');         -- pleat, 1/8 bin
    signal c_ka, c_kd : unsigned(7 downto 0) := to_unsigned(128, 8); -- smoothing across and down
    signal c_dl   : unsigned(5 downto 0) := to_unsigned(1, 6);       -- the smoothing's delay in bins
    signal c_gn   : unsigned(7 downto 0) := to_unsigned(86, 8);      -- gain x 64
    signal c_set  : unsigned(2 downto 0) := "000";
    signal c_pb   : unsigned(3 downto 0) := "0000";                  -- colour set's first entry / 16
    signal c_own  : std_logic := '1';
    signal c_dir, c_prs, c_pap : std_logic := '0';

    -- line engine
    signal a_ph   : unsigned(1 downto 0) := "00";
    signal a_go   : std_logic;
    signal a_top  : std_logic := '0';
    signal a_gw, a_gp : unsigned(5 downto 0) := (others => '0');
    signal a_l1   : unsigned(9 downto 0) := (others => '0');
    signal a_b2, a_bp : unsigned(10 downto 0) := (others => '0');
    signal a_p, a_d4 : unsigned(11 downto 0) := (others => '0');
    signal a_f    : std_logic := '0';
    signal n_cg : unsigned(5 downto 0);
    signal a_su, a_sv : signed(10 downto 0) := (others => '0');
    signal a_rwe  : std_logic;
    signal a_rwa  : unsigned(7 downto 0);
    signal a_rwd  : t_w;
    signal ga, ga1, ga2 : signed(9 downto 0) := to_signed(-4, 10);
    signal f_sd1, f_sd2, f_sd3, f_r, f_rd, f_uq, f_vq : unsigned(13 downto 0) := (others => '0');
    signal f_ld   : std_logic := '0';
    signal f_d    : signed(14 downto 0) := (others => '0');
    signal f_k    : unsigned(7 downto 0);
    signal f_p1   : signed(16 downto 0) := (others => '0');
    signal f_p2   : signed(18 downto 0) := (others => '0');
    signal f_sm   : signed(15 downto 0) := (others => '0');
    signal h0, h1, h3 : signed(13 downto 0) := (others => '0');
    signal h_ph   : unsigned(13 downto 0) := (others => '0');
    signal h_ad   : unsigned(11 downto 0);
    signal h_v, h_sn : unsigned(13 downto 0) := (others => '0');
    signal h_s2, h_sl : std_logic := '0';
    signal h_ss   : unsigned(8 downto 0) := (others => '0');
    signal h_fr   : unsigned(4 downto 0) := (others => '0');
    signal h_sp   : signed(14 downto 0) := (others => '0');
    signal x_ma, x_mn   : signed(14 downto 0) := (others => '0');
    signal x_mb   : unsigned(5 downto 0) := (others => '0');
    signal x_mp   : signed(20 downto 0) := (others => '0');
    signal x_sg   : std_logic := '0';
    signal x_b    : signed(11 downto 0) := (others => '0');
    signal x_ac, x_a, x_d : signed(19 downto 0) := (others => '0');
    signal x_dp : signed(17 downto 0) := (others => '0');
    type t_x is array (0 to 6) of signed(15 downto 0);               -- a sample's left end, 12.4: @43, 45 .. 55
    signal x_x    : t_x := (others => (others => '0'));
    signal x_s, x_sd : signed(11 downto 0) := (others => '0');       -- the slide alone, for Prism
    signal w_d    : signed(16 downto 0) := (others => '0');          -- @45: the sample's width, signed, 1/256
    signal w_a    : unsigned(15 downto 0) := (others => '0');        -- @46
    signal w_n    : std_logic := '0';
    signal w_ra   : unsigned(7 downto 0) := (others => '0');
    signal w_r    : unsigned(10 downto 0) := (others => '0');         -- @49
    signal w_rp, w_rq : signed(15 downto 0) := (others => '0');
    signal w_h    : unsigned(4 downto 0) := (others => '0');
    signal w_g    : unsigned(10 downto 0) := (others => '0');         -- @52: gain / width, 1/256
    -- what goes with a sample: narrow, half as narrow, turned over, under half a bin, middle offset(4)
    type t_fl is array (0 to 5) of std_logic_vector(7 downto 0);     -- @47, 49 .. 57
    signal w_f    : t_fl := (others => (others => '0'));
    signal n_c    : signed(10 downto 0) := to_signed(960, 11);       -- @45: the sample's own bin
    signal n_v    : std_logic_vector(0 to 5) := (others => '0');     -- @47, 49 .. 57
    signal l_rr   : t_w := (others => '0');
    signal l_l    : unsigned(8 downto 0) := (others => '0');
    signal l_k    : unsigned(6 downto 0) := (others => '0');
    signal l_uv, l_pw : t_w := (others => '0');
    signal l_pi1, l_pi2, l_pa : unsigned(7 downto 0) := (others => '0');
    signal l_a    : signed(6 downto 0);
    signal l_pm   : signed(13 downto 0) := (others => '0');
    signal l_m    : unsigned(8 downto 0) := (others => '0');
    signal l_p    : unsigned(9 downto 0) := (others => '0');        -- @52
    signal l_u, l_v : signed(7 downto 0) := (others => '0');         -- @51
    signal l_cb   : signed(7 downto 0) := (others => '0');
    signal l_q1, l_q2 : signed(15 downto 0) := (others => '0');
    signal l_q    : unsigned(9 downto 0) := (others => '0');         -- @55: light / width
    signal v_c1   : signed(11 downto 0) := (others => '0');
    signal v_c2   : signed(13 downto 0) := (others => '0');
    signal v_q    : signed(11 downto 0) := (others => '0');
    signal v_sg, v_ok : std_logic := '0';
    signal v_s1, v_s2, v_s3 : signed(11 downto 0) := (others => '0');
    signal v_a    : signed(12 downto 0) := (others => '0');          -- @56: the step in colour at a joint
    signal v_p    : signed(14 downto 0) := (others => '0');
    signal v_we   : std_logic := '0';

    -- deposits: light
    signal e_pa   : signed(15 downto 0) := (others => '0');
    signal e_of   : signed(5 downto 0) := (others => '0');
    signal e_p    : signed(15 downto 0) := (others => '0');          -- @55
    signal e_h    : signed(14 downto 0) := (others => '0');
    signal e_qd, e_l, e_h2 : unsigned(9 downto 0) := (others => '0');
    signal e_s0, e_s1, e_od, e_od1 : std_logic := '0';
    subtype t_a9 is unsigned(8 downto 0);
    signal e_ae0, e_ae1, e_ae2, e_ae3, e_ao0, e_ao1, e_ao2, e_ao3 : t_a9 := (others => '0');
    signal e_w    : std_logic_vector(0 to 3) := "0000";
    signal e_de, e_do : signed(10 downto 0) := (others => '0');
    signal e_sg   : std_logic := '0';
    signal e_qe, e_qo : t_w;
    signal e_re, e_ro, e_we, e_wo, e_we1, e_wo1 : signed(15 downto 0) := (others => '0');
    signal e_me1, e_me1d, e_me2, e_me3, e_mo1, e_mo1d, e_mo2, e_mo3 : std_logic := '0';
    -- deposits: colour
    signal f_h    : signed(14 downto 0) := (others => '0');
    signal f_qd, f_l, f_h2 : signed(12 downto 0) := (others => '0');
    signal f_od, f_od1, f_ch : std_logic := '0';
    signal f_ae0, f_ae1, f_ae2, f_ae3, f_ao0, f_ao1, f_ao2, f_ao3 : unsigned(7 downto 0) := (others => '0');
    signal f_w    : std_logic_vector(0 to 3) := "0000";
    signal f_de, f_do : signed(12 downto 0) := (others => '0');
    signal f_qe, f_qo : t_w;
    signal f_re, f_ro, f_we, f_wo : signed(13 downto 0) := (others => '0');
    signal f_me2, f_mo2 : std_logic := '0';

    -- display
    signal b_sh   : std_logic := '0';                                -- the line of sums on show
    signal d_n0   : std_logic := '1';
    signal d_c    : unsigned(10 downto 0) := (others => '0');        -- 0 at t4
    signal d_l, d_m : t_a9 := (others => '0');
    signal d_mp   : unsigned(7 downto 0) := (others => '0');
    signal d_f, d_fp : t_a9;
    signal d_go   : std_logic_vector(5 downto 0) := "000000";
    signal d_ok, d_ok2 : std_logic := '0';
    signal d_l0   : std_logic := '0';
    signal d_b1   : std_logic := '0';
    signal d_rl   : unsigned(15 downto 0) := (others => '0');
    signal d_rc   : signed(13 downto 0) := (others => '0');
    signal d_sl, d_sl1 : unsigned(15 downto 0) := (others => '0');   -- t9: the light, 8.8
    signal d_c1, d_c2, d_cx : signed(14 downto 0) := (others => '0');
    signal d_s1, d_s2, d_s3 : unsigned(1 downto 0) := "00";
    signal d_sf   : unsigned(1 downto 0) := "00";
    signal d_ov   : std_logic := '0';
    signal d_z, d_z1, d_z2 : unsigned(10 downto 0) := (others => '0');
    signal d_ck   : signed(10 downto 0) := (others => '0');
    signal d_g    : t_w := (others => '0');
    signal d_fr, d_fr1 : unsigned(2 downto 0) := (others => '0');
    signal d_gi, d_gg : unsigned(10 downto 0) := (others => '0');
    signal d_gs   : signed(8 downto 0) := (others => '0');
    signal d_lp1, d_lp2 : signed(16 downto 0) := (others => '0');
    signal d_cp1, d_cp2 : signed(14 downto 0) := (others => '0');
    signal d_ll   : unsigned(9 downto 0) := (others => '0');
    signal d_cc   : signed(15 downto 0) := (others => '0');
    signal d_cu   : signed(9 downto 0) := (others => '0');
    signal d_wh, d_nc : std_logic_vector(0 to 4) := (others => '0');
    signal m_e0wa, m_e0ra : t_a9;
    signal m_e0wd : t_w;
    signal m_e0we : std_logic;
    signal m_e1wa, m_e1ra : t_a9;
    signal m_e1wd : t_w;
    signal m_e1we : std_logic;
    signal m_o0wa, m_o0ra : t_a9;
    signal m_o0wd : t_w;
    signal m_o0we : std_logic;
    signal m_o1wa, m_o1ra : t_a9;
    signal m_o1wd : t_w;
    signal m_o1we : std_logic;
    signal m_f0wa, m_f0ra : t_a9;
    signal m_f0wd : t_w;
    signal m_f0we : std_logic;
    signal m_f1wa, m_f1ra : t_a9;
    signal m_f1wd : t_w;
    signal m_f1we : std_logic;
    signal m_p0wa, m_p0ra : t_a9;
    signal m_p0wd : t_w;
    signal m_p0we : std_logic;
    signal m_p1wa, m_p1ra : t_a9;
    signal m_p1wd : t_w;
    signal m_p1we : std_logic;
    signal a_rra, a_sra, a_xwa, a_pra : unsigned(7 downto 0);
    signal a_xwd : t_w;
    signal a_xwe : std_logic;
    signal a_wdu, a_wdv : std_logic;
    signal f_rs : t_w;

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
                when 0 | 4      => s_vc <= "11"; s_vstep <= "100"; s_wm1 <= to_unsigned(719, 11);    -- 480
                when 8 | 12     => s_vc <= "10"; s_vstep <= "100"; s_wm1 <= to_unsigned(719, 11);    -- 576
                when 5 | 6 | 14 => s_vc <= "01"; s_vstep <= "011"; s_wm1 <= to_unsigned(1279, 11);   -- 720p
                when others     => s_vc <= "00"; s_vstep <= "010"; s_wm1 <= to_unsigned(1919, 11);   -- 1080
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 8 | 1 | 2 | 10 => s_il <= '1';
                when others             => s_il <= '0';
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 2 | 4 | 6 | 10 | 14 => s_slow <= '0'; s_r50 <= '0';   -- 60 fields
                when 1 | 5 | 8 | 12          => s_slow <= '0'; s_r50 <= '1';   -- 50
                when 11 | 3 | 9              => s_slow <= '1'; s_r50 <= '1';   -- 25, 24
                when others                  => s_slow <= '1'; s_r50 <= '0';   -- 30
            end case;
            case to_integer(unsigned(s_tid)) is                                -- 45 x 65536 / lines a field
                when 0          => s_inc <= to_unsigned(12288, 16);
                when 4          => s_inc <= to_unsigned(6144, 16);
                when 8          => s_inc <= to_unsigned(10240, 16);
                when 12         => s_inc <= to_unsigned(5120, 16);
                when 5 | 6 | 14 => s_inc <= to_unsigned(4096, 16);
                when 1 | 2 | 10 => s_inc <= to_unsigned(5461, 16);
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
    -- Input latch, field start, counters
    ---------------------------------------------------------------------------
    p_in : process(clk)
    begin
        if rising_edge(clk) then
            s1_y  <= unsigned(data_in.y);
            s1_u  <= unsigned(data_in.v);              -- the hardware carries Cr on u and Cb on v
            s1_v  <= unsigned(data_in.u);
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            s2_y  <= s1_y;  s2_u <= s1_u;  s2_v <= s1_v;
            s2_hs <= s1_hs; s2_vs <= s1_vs; s2_fn <= s1_fn;
            s3_y  <= s2_y;  s3_u <= s2_u;  s3_v <= s2_v;
            s4_y  <= s3_y;  s4_u <= s3_u;  s4_v <= s3_v;
            s_av  <= s_av(C_LAT - 2 downto 5) & g_avid;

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

    -- syncs: written at t2, read so that s_rs_q is t(C_LAT - 1)
    p_rrs : process(clk)
    begin
        if rising_edge(clk) then
            r_rs(to_integer(s_wp)) <= "0000000000000" & s2_fn & s2_vs & s2_hs;
            s_rs_q <= r_rs(to_integer(s_wp - (C_LAT - 4)));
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
            -- the three phases at the line's start (1024 a period)
            v_y  := s_fy(18 downto 7);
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
    -- Source, level, camera strength.  s_l = (y - lo) x gain + grey, 0 .. 1023 at t10; s_u, s_v beside it
    -- (one multiplier: u of the even pixel, v of the odd one, both held for the pair)
    ---------------------------------------------------------------------------
    p_lvl : process(clk)
        variable v_d : signed(10 downto 0);
        variable v_c : signed(16 downto 0);
    begin
        if rising_edge(clk) then
            if s_sw(4) = '1' then
                s5_y <= s4_oy & "00";
                s5_u <= resize(s4_ou, 10);
                s5_v <= resize(s4_ov, 10);
            else
                s5_y <= s4_y;
                s5_u <= signed((not s4_u(9)) & s4_u(8 downto 0));
                s5_v <= signed((not s4_v(9)) & s4_v(8 downto 0));
            end if;

            v_d := signed(resize(s5_y, 11)) - signed(resize(s_lo, 11));
            if v_d(10) = '1' then
                s6_d <= (others => '0');
            else
                s6_d <= v_d;
            end if;
            if s_x(0) = '0' then s6_c <= s5_u; else s6_c <= s5_v; end if;

            s7_pa <= f_mul(s6_d, s_g(4 downto 0));
            s7_pb <= f_mul(s6_d, s_g(8 downto 5));
            s7_ca <= f_mul(s6_c, s_cg(3 downto 0));
            s7_cb <= f_mul(s6_c, s_cg(6 downto 4));

            s8_p  <= unsigned(resize(s7_pa, 19)) + unsigned(shift_left(resize(s7_pb, 19), 5));
            v_c   := resize(s7_ca, 17) + shift_left(resize(s7_cb, 17), 4);
            if v_c(16 downto 14) = "000" or v_c(16 downto 14) = "111" then
                s8_c <= v_c(14 downto 5);
            else
                s8_c <= (9 => v_c(16), others => not v_c(16));
            end if;

            s9_l <= resize(s8_p(18 downto 6), 14) + resize(s_off, 14);
            s9_c <= s8_c;
            if s9_l(13 downto 10) /= "0000" then
                s_l <= (others => '1');
            else
                s_l <= s9_l(9 downto 0);
            end if;
            if s_x(0) = '0' then                      -- pixel 2m at t9 (s_x is t5: 2m + 4)
                s_u <= s9_c;
                s_v <= s8_c;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Auto level: every 8th pixel of every 4th line. One field counts the samples beyond each bound (too many
    -- = the bound moves out by 32), the next those beyond a line 8 inside it, or 32 inside it every other time
    -- (too few = it moves in by as much).
    ---------------------------------------------------------------------------
    p_srv : process(clk)
    begin
        if rising_edge(clk) then
            -- "enough" is 1024 samples at 1080p, 512 at 1080i / 720p, 256 / 128 at SD; half that for moving in
            case s_vc is
                when "00"   => s_sel <= '0' & s_il & s_vpar(0);
                when "01"   => s_sel <= '0' & '1' & s_vpar(0);
                when others => s_sel <= '1' & s_il & s_vpar(0);
            end case;
            s_smp <= '0';
            if s_av(5) = '1' and s_x(2 downto 0) = "000" and s_ln(1 downto 0) = "00" then
                s_smp <= '1';
            end if;
            s_blo <= '0';
            if s5_y < s_lot then s_blo <= '1'; end if;
            s_bhi <= '0';
            if s5_y > s_hit then s_bhi <= '1'; end if;
            if s_fld = '1' then
                s_clo <= (others => '0');
                s_chi <= (others => '0');
            elsif s_smp = '1' then
                if s_blo = '1' then s_clo <= s_clo + 1; end if;
                if s_bhi = '1' then s_chi <= s_chi + 1; end if;
            end if;
            -- the flags hold what the field reached
            if st = 2 then
                s_flo <= '0';
                s_fhi <= '0';
            else
                case s_sel is
                    when "000"  => s_flo <= s_flo or s_clo(10); s_fhi <= s_fhi or s_chi(10);
                    when "001"  => s_flo <= s_flo or s_clo(9);  s_fhi <= s_fhi or s_chi(9);
                    when "010"  => s_flo <= s_flo or s_clo(9);  s_fhi <= s_fhi or s_chi(9);
                    when "011"  => s_flo <= s_flo or s_clo(8);  s_fhi <= s_fhi or s_chi(8);
                    when "100"  => s_flo <= s_flo or s_clo(8);  s_fhi <= s_fhi or s_chi(8);
                    when "101"  => s_flo <= s_flo or s_clo(7);  s_fhi <= s_fhi or s_chi(7);
                    when "110"  => s_flo <= s_flo or s_clo(7);  s_fhi <= s_fhi or s_chi(7);
                    when others => s_flo <= s_flo or s_clo(6);  s_fhi <= s_fhi or s_chi(6);
                end case;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Serial multiplier (m_a x m_b -> m_hi & m_lo) and divider (m_b / m_a -> m_lo), 16 clocks
    ---------------------------------------------------------------------------
    p_mu : process(clk)
        variable v_a, v_b, v_s : unsigned(12 downto 0);
        variable v_r : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            m_ok <= '0';
            if m_go = '1' then
                m_busy <= '1';
                m_cnt  <= (others => '1');
                m_hi   <= (others => '0');
                m_lo   <= m_b;
                m_d    <= m_a;
            elsif m_busy = '1' then
                m_cnt <= m_cnt - 1;
                if m_cnt = 0 then
                    m_ok   <= '1';
                    m_busy <= '0';
                end if;
                if m_dv = '1' then
                    v_a := m_hi & m_lo(15);
                    v_r := resize(v_a, 14) - resize(m_d, 14);
                    if v_r(13) = '0' then
                        m_hi <= v_r(11 downto 0);
                        m_lo <= m_lo(14 downto 0) & '1';
                    else
                        m_hi <= v_a(11 downto 0);
                        m_lo <= m_lo(14 downto 0) & '0';
                    end if;
                else
                    v_b := (others => '0');
                    if m_lo(0) = '1' then
                        v_b := resize(m_d, 13);
                    end if;
                    v_s  := resize(m_hi, 13) + v_b;
                    m_hi <= v_s(12 downto 1);
                    m_lo <= v_s(0) & m_lo(15 downto 1);
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Once a field, in vertical blanking: the controls, the level's two bounds and its gain
    ---------------------------------------------------------------------------
    p_ctl : process(clk)
        variable v_k5 : unsigned(8 downto 0);
        variable v_sw : unsigned(13 downto 0);
        variable v_dn : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            m_go  <= '0';
            m_a   <= unsigned(q_sin(11 downto 0));                        -- (operands count only in the clock where m_go is '1')
            m_b   <= resize(k_e(0), 16);
            v_k5 := unsigned(registers_in(4)(9 downto 1));
            if st(0) = '0' then v_k5 := shift_right(v_k5, 1); end if;
            v_sw := resize(m_hi, 14);
            if h_s2 = '1' then v_sw := not v_sw; end if;
            v_dn := m_hi(4 downto 0) & m_lo(15 downto 9);
            if st(2) = '1' and s_il = '1' then v_dn := shift_right(v_dn, 1); end if;
            if s_fld = '1' then
                st <= to_unsigned(1, 6);
            else
                case to_integer(st) is
                    when 0 => null;
                    when 1 =>
                        if f_move(unsigned(registers_in(5)), s_h6) then
                            s_h6 <= unsigned(registers_in(5));
                        end if;
                        s_sw <= registers_in(6)(4 downto 0);
                        if s_slow = '1' then
                            s_fc <= s_fc + 2;
                        else
                            s_fc <= s_fc + 1;
                        end if;
                        if s_ff /= 3 then
                            s_ff <= s_ff + 1;
                        end if;
                        s_rng <= s_hi - s_lo;
                        st <= st + 1;
                    when 2 =>
                        s_k6 <= resize(s_h6(9 downto 2), 9) + resize(s_h6(9 downto 9), 9);
                        if s_vpar(0) = '0' then
                            if s_flo = '1' then
                                if s_lo < 96 then s_lo <= to_unsigned(64, 10); else s_lo <= s_lo - 32; end if;
                            end if;
                            if s_fhi = '1' then
                                if s_hi > 908 then s_hi <= to_unsigned(940, 10); else s_hi <= s_hi + 32; end if;
                            end if;
                        elsif s_vpar(1) = '0' then
                            if s_rng >= 212 then
                                if s_flo = '0' then s_lo <= s_lo + 8; end if;
                                if s_fhi = '0' then s_hi <= s_hi - 8; end if;
                            end if;
                        elsif s_rng >= 260 then
                            if s_flo = '0' then s_lo <= s_lo + 32; end if;
                            if s_fhi = '0' then s_hi <= s_hi - 32; end if;
                        end if;
                        s_vpar <= s_vpar + 1;
                        st <= st + 1;
                    when 3 =>
                        s_rng <= s_hi - s_lo;
                        if s_vpar(0) = '0' then
                            s_lot <= s_lo;
                            s_hit <= s_hi;
                        elsif s_vpar(1) = '0' then
                            s_lot <= s_lo + 8;
                            s_hit <= s_hi - 8;
                        else
                            s_lot <= s_lo + 32;
                            s_hit <= s_hi - 32;
                        end if;
                        st <= st + 1;
                    when 4 =>
                        m_a  <= resize(s_rng, 12);
                        m_b  <= to_unsigned(65472, 16);
                        m_dv <= '1';
                        m_go <= '1';
                        st   <= st + 1;
                    when 5 =>                                             -- gain x camera strength
                        if m_ok = '1' then
                            m_a  <= resize(m_lo(8 downto 0), 12);
                            m_b  <= resize(s_k6, 16);
                            m_dv <= '0';
                            m_go <= '1';
                            st   <= st + 1;
                        end if;
                    when 6 =>
                        if m_ok = '1' then
                            s_g  <= m_hi(0) & m_lo(15 downto 8);
                            m_a  <= to_unsigned(C_SAT, 12);
                            m_b  <= resize(s_k6, 16);
                            m_go <= '1';
                            st   <= st + 1;
                        end if;
                    when 7 =>
                        if m_ok = '1' then
                            s_cg <= m_lo(14 downto 8);
                            m_a  <= to_unsigned(430, 12);
                            m_b  <= resize(s_k6, 16);
                            m_go <= '1';
                            st   <= st + 1;
                        end if;
                    when 8 =>
                        if m_ok = '1' then
                            s_off <= to_unsigned(430, 9) - (m_hi(0) & m_lo(15 downto 8));
                            st    <= st + 1;
                        end if;
                    when 9 =>                                             -- ease P12, K2, K1 and K3, one after the other
                        c_tab <= '1';
                        case to_integer(k_i) is
                            when 0      => k_t <= unsigned(registers_in(7));
                            when 1      => k_t <= unsigned(registers_in(1));
                            when 2      => k_t <= unsigned(registers_in(0));
                            when others => k_t <= unsigned(registers_in(2));
                        end case;
                        st <= st + 1;
                    when 10 =>
                        k_d <= signed(resize(k_t & (not s_slow and k_nz) & k_nz & k_nz, 14)) - signed(resize(k_e(0), 14));   -- 0 ends at exactly 0
                        st  <= st + 1;
                    when 11 =>                                            -- a knob at rest waits for 4 counts
                        if s_slow = '1' then
                            k_s <= resize(shift_right(k_d, 2), 11);
                        else
                            k_s <= resize(shift_right(k_d, 3), 11);
                        end if;
                        if k_m(0) = '0' and k_nz = '1' and (k_d(13 downto 5) = "000000000" or k_d(13 downto 5) = "111111111") then
                            k_s <= (others => '0');
                        end if;
                        st <= st + 1;
                    when 12 =>
                        k_e(0 to 2) <= k_e(1 to 3);
                        k_e(3)      <= unsigned(signed(k_e(0)) + resize(k_s, 13));
                        k_m         <= '0' & k_m(3 downto 1);
                        if k_s /= 0 then
                            k_m(3) <= '1';
                        end if;
                        k_i <= k_i + 1;
                        if k_i = 3 then st <= st + 1; else st <= to_unsigned(9, 6); end if;
                    when 13 =>                                            -- the phase: 3/4 of K5 a 60th of a second
                        k_ac <= k_ac + v_k5;
                        st   <= st + 1;
                    when 14 =>
                        k_ac <= k_ac + v_k5;
                        k_2  <= s_slow and not k_2;
                        if s_slow = '1' and k_2 = '0' then st <= to_unsigned(13, 6); else st <= st + 1; end if;
                    when 15 =>
                        c_dir <= s_sw(0) xor s_sw(3);
                        c_prs <= s_sw(1);
                        c_pap <= s_sw(2);
                        k_t   <= unsigned(registers_in(3));
                        st    <= st + 1;
                    when 16 => st <= st + 1;
                    when 17 =>                                            -- K4's step; the sway's sine meanwhile
                        c_sw <= '1';
                        m_a  <= unsigned(q_sin(11 downto 0));
                        m_b  <= resize(k_t, 16);
                        m_dv <= '0';
                        m_go <= '1';
                        st   <= st + 1;
                    when 18 =>
                        if k_e(0)(12 downto 1) < 573 then             -- the sway fades out where the turn does
                            m_a <= resize(k_e(0)(12 downto 1), 12);
                        else
                            m_a <= to_unsigned(573, 12);
                        end if;
                        m_b  <= h_sn & "00";
                        if m_ok = '1' then
                            if s_ff /= 3 or (m_lo(9 downto 6) /= "0000" and m_lo(9 downto 6) /= "1111")
                               or m_lo(12 downto 6) = "0000000" or m_lo(12 downto 6) = "1011111" then
                                c_set <= m_lo(12 downto 10);
                            end if;
                            m_go <= '1';
                            st   <= st + 1;
                        end if;
                    when 19 =>
                        c_own <= '0';
                        case to_integer(c_set) is
                            when 0      => c_own <= '1';
                            when 1      => c_pb <= to_unsigned(0, 4);
                            when 2      => c_pb <= to_unsigned(3, 4);
                            when 3      => c_pb <= to_unsigned(6, 4);
                            when 4      => c_pb <= to_unsigned(9, 4);
                            when others => c_pb <= to_unsigned(12, 4);
                        end case;
                        if m_ok = '1' then
                            k_tu <= resize(k_e(0), 14) + v_sw;
                            c_sw <= '0';
                            st   <= st + 1;
                        end if;
                    when 20 => st <= st + 1;
                    when 21 =>                                            -- slide: turn x 310 bins, in 1/8
                        k_e(0 to 2) <= k_e(1 to 3);
                        k_e(3)      <= k_e(0);
                        m_a  <= unsigned(q_sin(11 downto 0));
                        m_b  <= resize(k_tu, 16);
                        m_go <= '1';
                        st   <= st + 1;
                    when 22 | 23 =>                                       -- pleat: up to 85 bins; weave: 2 ** (4.5 x K1)
                        m_a  <= unsigned(q_sin(11 downto 0));
                        m_b  <= resize(k_e(0), 16);
                        if m_ok = '1' then
                            if st(0) = '0' then
                                c_t <= m_hi(7 downto 0) & m_lo(15 downto 12);
                            else
                                c_a <= m_hi(5 downto 0) & m_lo(15 downto 12);
                            end if;
                            k_e(0 to 2) <= k_e(1 to 3);
                            k_e(3)      <= k_e(0);
                            m_go <= '1';
                            st   <= st + 1;
                        end if;
                    when 24 | 34 =>
                        if m_ok = '1' then
                            k_pw <= "00001" & m_lo(15 downto 8);
                            k_sh <= m_hi(2 downto 0);
                            st   <= st + 1;
                        end if;
                    when 25 | 35 =>
                        if k_sh = 0 then
                            st <= st + 1;
                        else
                            k_pw <= k_pw(11 downto 0) & '0';
                            k_sh <= k_sh - 1;
                        end if;
                    when 26 | 36 =>
                        m_a  <= unsigned(q_sin(11 downto 0));
                        m_b  <= resize(k_pw, 16);
                        m_go <= '1';
                        st   <= st + 1;
                    when 27 | 31 =>                                       -- 1 / coefficient, in 1/128
                        if m_ok = '1' then
                            k_dn <= v_dn + 134;
                            st <= st + 1;
                        end if;
                    when 28 =>                                            -- across: a whole number of bins of delay (4 / k - 4),
                        m_a  <= resize(k_dn(11 downto 5), 12);            -- and the coefficient that gives just that
                        m_b  <= to_unsigned(1024, 16) or resize(k_dn(11 downto 6), 16);
                        m_dv <= '1';
                        m_go <= '1';
                        st   <= st + 1;
                    when 29 =>
                        m_a  <= unsigned(q_sin(11 downto 0));
                        m_b  <= resize(k_pw, 16);
                        if m_ok = '1' then
                            c_ka <= m_lo(7 downto 0);
                            c_dl <= k_dn(10 downto 5) - 4;
                            m_dv <= '0';
                            m_go <= '1';
                            st   <= to_unsigned(31, 6);
                        end if;
                    when 32 =>
                        m_a  <= k_dn;
                        m_b  <= to_unsigned(65472, 16);
                        m_dv <= '1';
                        m_go <= '1';
                        st   <= st + 1;
                    when 33 =>                                            -- glow: 2 ** (2.87 x K3) x 0.47
                        m_a  <= unsigned(q_sin(11 downto 0));
                        m_b  <= resize(k_e(0), 16);
                        if m_ok = '1' then
                            c_kd <= m_lo(8 downto 1);
                            k_e(0 to 2) <= k_e(1 to 3);
                            k_e(3)      <= k_e(0);
                            m_dv <= '0';
                            m_go <= '1';
                            st   <= st + 1;
                        end if;
                    when 37 =>
                        if m_ok = '1' then
                            c_gn  <= m_lo(15 downto 8);
                            c_tab <= '0';
                            st    <= (others => '0');
                        end if;
                    when others => st <= (others => '0');
                end case;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- SHEET. The line engine's clock: a_ph = "@" mod 4
    ---------------------------------------------------------------------------
    k_nz <= '0' when k_t = 0 else '1';
    a_go <= '1' when s_av(9) = '1' and s_av(10) = '0' else '0';

    p_time : process(clk)
    begin
        if rising_edge(clk) then
            -- the height down the screen, for Osc (45 x 65536 a field)
            if s_fld = '1' then
                s_fy <= (others => '0');
            elsif s_av(7) = '1' and s_av(6) = '0' then
                s_fy <= s_fy + resize(s_inc(15 downto 3), 19);
            end if;

            if a_go = '1' then
                a_ph  <= "00";
                ga    <= to_signed(-4, 10);
                ga1   <= to_signed(-4, 10);
                ga2   <= to_signed(-4, 10);
                n_c   <= signed(resize(not c_dl, 11) or "11111000000") - 22;
                x_b   <= signed(resize(not c_dl, 12) or "111111000000") - 17;
                a_gw  <= (others => '0');
                a_top <= '0';
                if s_ln = 0 then a_top <= '1'; end if;
            else
                a_ph <= a_ph + 1;
                if a_ph = 1 then
                    ga2 <= ga1;
                    ga1 <= ga;
                    if ga /= -512 then
                        ga <= ga + 1;
                    end if;
                    x_b <= x_b + 2;
                end if;
                if a_ph(0) = '0' and n_c(10 downto 5) /= "011111" then
                    n_c <= n_c + 1;
                end if;
                if a_ph = 3 then
                    a_gw <= a_gw + 1;
                end if;
            end if;
            if a_ph = 3 then
                a_gp <= a_gw;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Light over 4 pixels in 2-pixel steps (sharp enough, no grain), depth and colour a group; the ring that holds
    -- light and colour back while the depth is smoothed: 4 words a group (two lights, colour, spare)
    ---------------------------------------------------------------------------
    a_rwe <= '1';
    n_cg  <= unsigned(n_c(6 downto 1)) + unsigned'("" & n_c(0));   -- the colour group of samples n, n + 1, never the one before the line
    a_rwa <= a_gw & "00" when a_ph = 3 else a_gp & "10" when a_ph = 0 else a_gp & "01" when a_ph = 1 else "0000" & a_gw(1 downto 0) & "11";
    a_rwd <= std_logic_vector(a_su(10 downto 3)) & std_logic_vector(a_sv(10 downto 3)) when a_ph = 0
             else "0000" & std_logic_vector(x_s) when a_ph = 2 else "000000" & std_logic_vector(a_p(11 downto 2));
    a_rra <= unsigned(n_c(6 downto 1)) & '0' & n_c(0) when a_ph(0) = '1' else n_cg & "10" when a_ph(1) = '0' else "0000" & (a_gw(1 downto 0) + 1) & "11";

    p_pre : process(clk)
    begin
        if rising_edge(clk) then
            a_l1 <= s_l;
            if a_ph(0) = '1' then
                a_b2 <= resize(s_l, 11) + resize(a_l1, 11);
                a_bp <= a_b2;
                a_f  <= '0';
                if a_ph = 1 and s_av(12) = '0' then             -- the line's first pair
                    a_f <= '1';
                end if;
            elsif s_av(11) = '1' then                           -- held through blanking
                if a_f = '1' then
                    a_p <= a_b2 & '0';
                else
                    a_p <= resize(a_b2, 12) + resize(a_bp, 12);
                end if;
            end if;
            if a_ph = 1 and s_av(12) = '1' then                 -- held after the line's end
                a_d4 <= a_p;
            end if;
            if s_av(10) = '0' then
                null;                                           -- held through blanking: the last group's colour
            elsif a_ph = 1 then
                a_su <= resize(s_u, 11);
                a_sv <= resize(s_v, 11);
            elsif a_ph = 3 then
                a_su <= a_su + resize(s_u, 11);
                a_sv <= a_sv + resize(s_v, 11);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Depth: one unit, s += (x - s) k, four times a group: two steps across, two down (against the line above)
    ---------------------------------------------------------------------------
    f_k <= (others => '1') when f_ld = '1' else c_ka when a_ph = 0 or a_ph = 3 else c_kd;
    a_wdu <= '1' when a_ph = 0 and ga1(9) = '0' else '0';
    a_wdv <= '1' when a_ph = 1 and ga2(9) = '0' else '0';

    p_dep : process(clk)
        variable v_x, v_s : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            f_uq <= unsigned(q_du(13 downto 0));
            f_vq <= unsigned(q_dv(13 downto 0));
            if a_ph = 2 then v_x := a_d4 & "00"; else v_x := f_rd; end if;
            if a_ph(0) = '0' then v_s := f_uq; else v_s := f_vq; end if;
            f_ld <= a_top;
            if a_ph(1) = '1' then
                v_s  := f_r;
                f_ld <= ga(9) and (a_ph(0) or not ga(0));
            end if;
            f_d   <= signed(resize(v_x, 15)) - signed(resize(v_s, 15));
            f_sd1 <= v_s;
            f_p1  <= f_mul(f_d(14 downto 2), f_k(3 downto 0));
            f_p2  <= f_mul(f_d, f_k(7 downto 4));
            f_sd2 <= f_sd1;
            f_sm  <= resize(shift_right(f_p1, 4), 16) + resize(shift_right(f_p2, 2), 16);     -- x 4 / 1
            f_sd3 <= f_sd2;
            f_r   <= f_sd3 + unsigned(f_sm(15 downto 2));
            f_rd  <= f_r;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Where a group goes: X = its place + depth x slide + pleat x sin(3 turns of depth + phase), in 1/256 bin.
    -- One 15 x 6 multiplier, four products a group.
    ---------------------------------------------------------------------------
    h_ad  <= h_ph(11 downto 0) when h_ph(12) = '0' else not h_ph(11 downto 0);
    a_sra <= '1' & st(4 downto 0) & unsigned(s_vc) when c_tab = '1' and c_sw = '0' else '0' & h_ad(11 downto 6) & a_ph(0);

    p_shift : process(clk)
        variable v_a : signed(19 downto 0);
    begin
        if rising_edge(clk) then
            case to_integer(a_ph) is
                when 1 =>
                    h0 <= signed((not f_r(13)) & f_r(12 downto 0));
                    h1 <= h0;
                    h_v  <= unsigned(q_sin(13 downto 0));
                    h_sl <= h_ph(13);
                when 2 =>
                    if c_sw = '1' then h3 <= (others => '0'); else h3 <= h0 + shift_left(h0, 1); end if;
                    h_ss <= unsigned(q_sin(8 downto 0));
                when 3 =>
                    h_ph <= unsigned(h3) + k_ac(16 downto 3);
                    h_sp <= f_mul(f_s(h_ss), h_fr);
                when others =>
                    h_fr <= h_ad(5 downto 1);
                    h_sn <= h_v + unsigned(h_sp(13 downto 5));
                    h_s2 <= h_sl;
            end case;
            -- operands and products (x_mn: chosen a clock early, so that x_ma can sit beside the multiplier)
            if a_ph = 0 then
                x_mn <= resize(h1, 15);
            elsif a_ph = 2 then
                x_mn <= f_s(h_sn);
            end if;
            case to_integer(a_ph) is
                when 1      => x_ma <= x_mn;                x_mb <= c_t(5 downto 0);
                when 2      =>                              x_mb <= c_t(11 downto 6);
                when 3      => x_ma <= x_mn;                x_mb <= c_a(5 downto 0);
                when others =>                              x_mb <= "00" & c_a(9 downto 6);
            end case;
            x_mp <= f_mul(x_ma, x_mb);
            if a_ph = 2 then x_sg <= c_dir; elsif a_ph = 0 then x_sg <= h_s2; end if;
            if a_ph(0) = '1' then
                v_a := resize(shift_right(x_mp, 9), 20);
            else
                v_a := resize(shift_right(x_mp, 3), 20);
            end if;
            if x_sg = '1' then v_a := not v_a; end if;
            if a_ph = 3 then
                x_ac <= (shift_left(resize(x_b, 20), 8) or to_signed(128, 20)) + v_a;
            else
                x_ac <= x_ac + v_a;
            end if;
            if a_ph = 1 then
                x_s <= resize(x_ac(19 downto 5) - (shift_left(resize(x_b, 15), 3) or to_signed(4, 15)), 12);
            end if;
            if a_ph = 3 then                                             -- @4j + 39
                x_d  <= x_ac - x_a;
                x_dp <= x_d(17 downto 0);
            end if;
            if a_ph = 0 then
                x_a <= x_a + x_d;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- A sample's left end and width, from the groups by a quadratic spline; gain / width
    ---------------------------------------------------------------------------
    p_wid : process(clk)
        variable v_a, v_q : signed(19 downto 0);
        variable v_d, v_e : signed(18 downto 0);
        variable v_x : signed(20 downto 0);
        variable v_g : unsigned(3 downto 0);
        variable v_m : unsigned(15 downto 0);
    begin
        if rising_edge(clk) then
            if a_ph(0) = '0' then
                v_q := shift_right(x_d, 2);
                v_a := x_a;
                if a_ph(1) = '1' then v_q := not v_q; end if;
                v_a := v_a + v_q;
                x_x(0) <= v_a(19 downto 4);
                x_x(4) <= signed(q_pal);                    -- @51
                x_x(5 to 6) <= x_x(4 to 5);
                v_d := x_d(18 downto 0);
                if a_ph(1) = '1' then v_e := x_d(18 downto 0); else v_e := resize(x_dp, 19); end if;
                v_d := v_d + v_e;
                w_d <= v_d(18 downto 2);
            end if;
            -- @46
            w_n <= w_d(16);
            if w_d(16) = '1' then w_a <= unsigned(not w_d(15 downto 0)); else w_a <= unsigned(w_d(15 downto 0)); end if;
            -- @47: 1 / w. Under one bin the light stops at 1 (below), the colour goes on to 2: a tight fold keeps its colour
            if    w_a(15 downto 14) /= "00" then w_ra <= "11111" & w_a(15 downto 13);
            elsif w_a(13) = '1' then w_ra <= "11110" & w_a(12 downto 10);
            elsif w_a(12) = '1' then w_ra <= "1110" & w_a(11 downto 8);
            elsif w_a(11) = '1' then w_ra <= "110" & w_a(10 downto 6);
            elsif w_a(10) = '1' then w_ra <= "101" & w_a(9 downto 5);
            elsif w_a(9) = '1'  then w_ra <= "01" & w_a(8 downto 3);
            elsif w_a(8) = '1'  then w_ra <= "00" & w_a(7 downto 2);
            elsif c_prs = '1'   then w_ra <= "00000000";
            elsif w_a(7) = '1'  then w_ra <= "100" & w_a(6 downto 2);
            else                     w_ra <= "10000000"; end if;
            if a_ph(0) = '0' then
                w_f(1 to 5) <= w_f(0 to 4);
                w_f(0) <= (others => '0');
                if w_a(15 downto 8) = "00000000" then w_f(0)(0) <= '1'; end if;
                w_f(0)(2) <= w_n;
                if w_n = '1' or w_a(15 downto 7) = "000000000" then w_f(0)(3) <= '1'; end if;
                w_f(0)(7 downto 4) <= std_logic_vector(w_d(8 downto 5));
                n_v <= '0' & n_v(0 to 4);
                if n_c(10) = '0' and unsigned(n_c(9 downto 0)) <= s_wm1(10 downto 1) then n_v(0) <= '1'; end if;
            end if;
            w_r <= unsigned(q_rec(10 downto 0));                          -- @49
            if a_ph(0) = '1' then v_g := c_gn(3 downto 0); else v_g := c_gn(7 downto 4); end if;
            w_rp <= f_mul(f_s(w_r), v_g);
            w_rq <= w_rp;
            if a_ph(0) = '1' then
                v_m := unsigned(w_rp) + resize(unsigned(w_rq(14 downto 4)), 16);
                w_g <= v_m(14 downto 4);                                 -- @52
                w_h <= v_m(8 downto 4);
                if w_f(2)(0) = '1' then w_h <= c_gn(2 downto 0) & "00"; end if;
            else
                w_h <= w_g(9 downto 5);
                if w_f(2)(0) = '1' then w_h <= c_gn(7 downto 3); end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- What a sample carries: its light and colour, or a colour set's by depth x light; Paper; x gain / width
    ---------------------------------------------------------------------------
    p_load : process(clk)
        variable v_l : unsigned(6 downto 0);
        variable v_c : signed(7 downto 0);
        variable v_s : signed(18 downto 0);
        variable v_r : unsigned(4 downto 0);
        variable v_i : unsigned(9 downto 0);
        variable v_t : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            -- the colour set's entry: 48 depths, the step between two dithered
            if a_ph = 1 then
                v_i := unsigned(not h0(13) & h0(12 downto 6)) + resize(unsigned(not h0(13) & h0(12 downto 6)) & '0', 10)
                       + unsigned'((x_b(1) xor s_ln(0)) & s_ln(0) & (x_b(2) xor s_ln(1)) & s_ln(1));
                if v_i(9 downto 8) = "11" then
                    l_pi1 <= to_unsigned(47, 8);
                else
                    l_pi1 <= "00" & v_i(9 downto 4);
                end if;
                l_pi2 <= l_pi1;
                l_pa  <= (l_pi2(7 downto 4) + c_pb) & l_pi2(3 downto 0);
            end if;
            if a_ph = 1 then l_pw <= q_pal; end if;

            l_rr <= q_ring;                                              -- @47 light, @48 colour
            if a_ph(0) = '1' then
                l_l <= unsigned(l_rr(9 downto 1));                       -- @48
                v_l := unsigned(l_rr(9 downto 3));
                l_k <= v_l + resize(not v_l(6 downto 3), 7);             -- x 7/8 + 1/8
            elsif a_ph(1) = '1' then
                l_uv <= l_rr;
            else
                x_sd <= signed(l_rr(11 downto 0));                       -- @4j + 53
            end if;
            if a_ph(0) = '1' then
                l_a <= f_s(unsigned(l_pw(15 downto 10)));
            elsif a_ph(1) = '0' then
                l_a <= resize(signed(l_pw(9 downto 5)), 7);
            else
                l_a <= resize(signed(l_pw(4 downto 0)), 7);
            end if;
            l_pm <= f_mul(l_a, l_k);
            if a_ph(0) = '1' then                                        -- @50
                if c_own = '1' then l_m <= l_l; else l_m <= unsigned(l_pm(12 downto 4)); end if;
            end if;
            if a_ph(0) = '1' then
                if c_pap = '1' then
                    l_p <= resize(not l_m, 10) + 21;                     -- 1.04 - l
                else
                    l_p <= '0' & l_m;
                end if;
            else
                if c_own = '1' then                                      -- @51
                    l_u <= signed(l_uv(15 downto 8));
                    l_v <= signed(l_uv(7 downto 0));
                elsif a_ph(1) = '1' then
                    l_u <= l_pm(11 downto 4);
                else
                    l_v <= l_pm(11 downto 4);
                end if;
            end if;
            -- light / width, @55
            l_q1 <= f_mul(f_s(l_p), w_h);
            l_q2 <= l_q1;
            if a_ph(0) = '0' then
                v_s := resize(l_q1, 19) + resize(shift_right(l_q2, 5), 19);
                l_q <= unsigned(v_s(13 downto 4));
            end if;
            -- colour / width: Cb, then Cr
            if a_ph(0) = '1' then v_c := l_u; else v_c := l_v; end if;
            l_cb <= v_c;
            v_c1 <= f_mul(l_cb, w_g(4 downto 1));
            v_c2 <= f_mul(l_cb, w_g(10 downto 5));
            v_s  := shift_left(resize(v_c1, 19), 1) + shift_left(resize(v_c2, 19), 5);
            v_q  <= v_s(18 downto 7);                                    -- @54 Cb, @55 Cr
            -- which way the sample lies (in Prism Cb slides twice as far and Cr stays)
            if c_prs = '0' then
                v_sg <= w_f(3)(2) xor c_pap;
            else
                v_sg <= (w_f(3)(3) and a_ph(0)) xor c_pap;
            end if;
            v_ok <= n_v(3);
            if v_ok = '0' then
                v_s1 <= (others => '0');
            elsif v_sg = '1' then
                v_s1 <= not v_q;
            else
                v_s1 <= v_q;
            end if;
            v_s2 <= v_s1;
            v_s3 <= v_s2;
            v_a  <= resize(v_s1, 13) - resize(v_s3, 13);                 -- @56, @57
            if a_ph(0) = '1' then v_we <= n_v(4) or n_v(5); end if;
            v_t  := (others => '0');
            if c_prs = '1' then
                v_t := resize(x_sd, 14);
                if a_ph(0) = '0' then v_t := not v_t; end if;
            end if;
            v_p  <= x_x(6)(15 downto 1) + resize(v_t, 15);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Light: a step up where the sample begins, the same step down where it ends (at least one bin apart), each
    -- split between two bins. Read, add and write back take 3 clocks: sums on their way are handed on.
    ---------------------------------------------------------------------------
    p_dl : process(clk)
        variable v_n : unsigned(9 downto 0);
        variable v_f : unsigned(3 downto 0);
        variable v_u : unsigned(9 downto 0);
        variable v_b : signed(15 downto 0);
        variable v_o : std_logic_vector(5 downto 0);
    begin
        if rising_edge(clk) then
            if a_ph(0) = '0' and w_f(3)(0) = '0' then e_pa <= x_x(4); else e_pa <= x_x(5); end if;
            e_of <= (others => '0');
            if w_f(3)(0) = '1' then
                v_o  := a_ph(0) & a_ph(0) & (not w_f(3)(7)) & w_f(3)(6 downto 4);
                e_of <= signed(v_o);
            end if;
            e_p <= e_pa + resize(e_of, 16);
            -- @55 / @56: the two ends
            v_n := unsigned(e_p(13 downto 4));
            v_f := unsigned(e_p(3 downto 0));
            if e_p(15) = '1' then
                v_n := (others => '0');
                v_f := (others => '0');
            end if;
            v_u    := v_n + 1;
            e_ae0  <= v_u(9 downto 1);
            e_ao0  <= v_n(9 downto 1);
            e_od   <= v_n(0);
            e_w(0) <= n_v(4) and (e_p(15) or not (e_p(14) or (e_p(13) and e_p(12) and e_p(11) and e_p(10) and e_p(9) and e_p(8))));
            e_h    <= f_mul(f_s(l_q), v_f);
            e_qd   <= l_q;
            e_s0   <= (w_f(4)(2) and not w_f(4)(0)) xor not a_ph(0);
            e_l    <= e_qd - unsigned(e_h(13 downto 4));
            e_h2   <= unsigned(e_h(13 downto 4));
            e_od1  <= e_od;
            e_s1   <= e_s0;
            e_w(1 to 3) <= e_w(0 to 2);
            e_ae1  <= e_ae0; e_ae2 <= e_ae1; e_ae3 <= e_ae2;
            e_ao1  <= e_ao0; e_ao2 <= e_ao1; e_ao3 <= e_ao2;
            if e_od1 = '1' then v_u := e_h2; else v_u := e_l; end if;
            e_de <= f_s(v_u) xor (10 downto 0 => e_s1);
            if e_od1 = '1' then v_u := e_l; else v_u := e_h2; end if;
            e_do <= f_s(v_u) xor (10 downto 0 => e_s1);
            e_sg <= e_s1;
            e_me1 <= '0'; e_me2 <= '0'; e_me3 <= '0';
            e_mo1 <= '0'; e_mo2 <= '0'; e_mo3 <= '0';
            if e_ae0 = e_ae1 then e_me1 <= e_w(1); end if;
            if e_ae0 = e_ae2 then e_me2 <= e_w(2); end if;
            if e_ae0 = e_ae3 then e_me3 <= e_w(3); end if;
            if e_ao0 = e_ao1 then e_mo1 <= e_w(1); end if;
            if e_ao0 = e_ao2 then e_mo2 <= e_w(2); end if;
            if e_ao0 = e_ao3 then e_mo3 <= e_w(3); end if;
            e_me1d <= e_me1;
            e_mo1d <= e_mo1;
            if e_me2 = '1' then v_b := e_we; else v_b := e_we1; end if;
            if e_me2 = '1' or e_me3 = '1' then e_re <= v_b; else e_re <= signed(e_qe); end if;
            if e_mo2 = '1' then v_b := e_wo; else v_b := e_wo1; end if;
            if e_mo2 = '1' or e_mo3 = '1' then e_ro <= v_b; else e_ro <= signed(e_qo); end if;
            if e_me1d = '1' then v_b := e_we; else v_b := e_re; end if;
            e_we <= f_adc(v_b, e_de, e_sg);
            if e_mo1d = '1' then v_b := e_wo; else v_b := e_ro; end if;
            e_wo <= f_adc(v_b, e_do, e_sg);
            e_we1 <= e_we;
            e_wo1 <= e_wo;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Colour: one step a sample where two samples meet, in 4-pixel bins, Cb and Cr turn about
    ---------------------------------------------------------------------------
    p_dc : process(clk)
        variable v_n : unsigned(8 downto 0);
        variable v_f : unsigned(1 downto 0);
        variable v_u : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            v_n := unsigned(v_p(12 downto 4));
            v_f := unsigned(v_p(3 downto 2));
            if v_p(14) = '1' then
                v_n := (others => '0');
                v_f := (others => '0');
            end if;
            v_u    := v_n + 1;
            f_ae0  <= v_u(8 downto 1);
            f_ao0  <= v_n(8 downto 1);
            f_od   <= v_n(0);
            f_w(0) <= v_we and (v_p(14) or not (v_p(13) or (v_p(12) and v_p(11) and v_p(10) and v_p(9) and v_p(8) and v_p(7))));
            f_h    <= f_mul(v_a, v_f);
            f_qd   <= v_a;
            f_l    <= f_qd - f_h(14 downto 2);
            f_h2   <= f_h(14 downto 2);
            f_od1  <= f_od;
            f_w(1 to 3) <= f_w(0 to 2);
            f_ae1  <= f_ae0; f_ae2 <= f_ae1; f_ae3 <= f_ae2;
            f_ao1  <= f_ao0; f_ao2 <= f_ao1; f_ao3 <= f_ao2;
            if f_od1 = '1' then f_de <= f_h2; f_do <= f_l; else f_de <= f_l; f_do <= f_h2; end if;
            f_me2 <= '0'; f_mo2 <= '0';
            if f_ae0 = f_ae2 then f_me2 <= f_w(2); end if;
            if f_ao0 = f_ao2 then f_mo2 <= f_w(2); end if;
            if f_me2 = '1' then f_re <= f_we; else f_re <= signed(f_qe(13 downto 0)); end if;
            if f_mo2 = '1' then f_ro <= f_wo; else f_ro <= signed(f_qo(13 downto 0)); end if;
            f_we <= f_re + resize(f_de, 14);
            f_wo <= f_ro + resize(f_do, 14);
        end if;
    end process;

    a_xwe <= not a_ph(0);
    a_xwd <= std_logic_vector(x_x(0));
    a_xwa <= "111111" & unsigned(n_c(1 downto 0));
    a_pra <= l_pa when a_ph(0) = '0' else "111111" & (unsigned(n_c(1 downto 0)) + 1);
    f_rs <= "00" & std_logic_vector(f_r);
    m_e0wa <= d_l when b_sh = '0' else e_ae3;
    m_e0wd <= (others => '0') when b_sh = '0' else std_logic_vector(e_we);
    m_e0we <= d_ok when b_sh = '0' else e_w(3);
    m_e0ra <= d_c(10 downto 2) when b_sh = '0' else e_ae0;
    m_o0wa <= d_l when b_sh = '0' else e_ao3;
    m_o0wd <= (others => '0') when b_sh = '0' else std_logic_vector(e_wo);
    m_o0we <= d_ok when b_sh = '0' else e_w(3);
    m_o0ra <= d_c(10 downto 2) when b_sh = '0' else e_ao0;
    m_e1wa <= d_l when b_sh = '1' else e_ae3;
    m_e1wd <= (others => '0') when b_sh = '1' else std_logic_vector(e_we);
    m_e1we <= d_ok when b_sh = '1' else e_w(3);
    m_e1ra <= d_c(10 downto 2) when b_sh = '1' else e_ae0;
    m_o1wa <= d_l when b_sh = '1' else e_ao3;
    m_o1wd <= (others => '0') when b_sh = '1' else std_logic_vector(e_wo);
    m_o1we <= d_ok when b_sh = '1' else e_w(3);
    m_o1ra <= d_c(10 downto 2) when b_sh = '1' else e_ao0;
    m_f0wa <= d_fp when b_sh = '0' else a_ph(0) & f_ae3;
    m_f0wd <= (others => '0') when b_sh = '0' else "00" & std_logic_vector(f_we);
    m_f0we <= d_ok2 when b_sh = '0' else f_w(3);
    m_f0ra <= d_f when b_sh = '0' else not a_ph(0) & f_ae0;
    m_p0wa <= d_fp when b_sh = '0' else a_ph(0) & f_ao3;
    m_p0wd <= (others => '0') when b_sh = '0' else "00" & std_logic_vector(f_wo);
    m_p0we <= d_ok2 when b_sh = '0' else f_w(3);
    m_p0ra <= d_f when b_sh = '0' else not a_ph(0) & f_ao0;
    m_f1wa <= d_fp when b_sh = '1' else a_ph(0) & f_ae3;
    m_f1wd <= (others => '0') when b_sh = '1' else "00" & std_logic_vector(f_we);
    m_f1we <= d_ok2 when b_sh = '1' else f_w(3);
    m_f1ra <= d_f when b_sh = '1' else not a_ph(0) & f_ae0;
    m_p1wa <= d_fp when b_sh = '1' else a_ph(0) & f_ao3;
    m_p1wd <= (others => '0') when b_sh = '1' else "00" & std_logic_vector(f_wo);
    m_p1we <= d_ok2 when b_sh = '1' else f_w(3);
    m_p1ra <= d_f when b_sh = '1' else not a_ph(0) & f_ao0;
    e_qe <= q_e1 when b_sh = '0' else q_e0;
    e_qo <= q_o1 when b_sh = '0' else q_o0;
    f_qe <= q_f1 when b_sh = '0' else q_f0;
    f_qo <= q_p1 when b_sh = '0' else q_p0;

    p_rring : process(clk)
    begin
        if rising_edge(clk) then
            if a_rwe = '1' then
                r_ring(to_integer(a_rwa)) <= a_rwd;
            end if;
            q_ring <= r_ring(to_integer(a_rra));
        end if;
    end process;

    p_rdu : process(clk)
    begin
        if rising_edge(clk) then
            if a_wdu = '1' then
                r_duh(to_integer(unsigned(ga1(8 downto 0)))) <= f_rs(15 downto 8);
                r_dul(to_integer(unsigned(ga1(8 downto 0)))) <= f_rs(7 downto 0);
            end if;
            q_du(15 downto 8) <= r_duh(to_integer(unsigned(ga(8 downto 0))));
            q_du(7 downto 0)  <= r_dul(to_integer(unsigned(ga(8 downto 0))));
        end if;
    end process;

    p_rdv : process(clk)
    begin
        if rising_edge(clk) then
            if a_wdv = '1' then
                r_dvh(to_integer(unsigned(ga2(8 downto 0)))) <= f_rs(15 downto 8);
                r_dvl(to_integer(unsigned(ga2(8 downto 0)))) <= f_rs(7 downto 0);
            end if;
            q_dv(15 downto 8) <= r_dvh(to_integer(unsigned(ga1(8 downto 0))));
            q_dv(7 downto 0)  <= r_dvl(to_integer(unsigned(ga1(8 downto 0))));
        end if;
    end process;

    p_rsin : process(clk)
    begin
        if rising_edge(clk) then
            q_sin <= r_sin(to_integer(a_sra));
        end if;
    end process;

    p_rrec : process(clk)
    begin
        if rising_edge(clk) then
            q_rec <= r_rec(to_integer(w_ra));
        end if;
    end process;

    p_rcur : process(clk)
    begin
        if rising_edge(clk) then
            q_cur <= r_cur(to_integer(d_z(10 downto 3)));
        end if;
    end process;

    p_rpal : process(clk)
    begin
        if rising_edge(clk) then
            if a_xwe = '1' then
                r_pal(to_integer(a_xwa)) <= a_xwd;
            end if;
            q_pal <= r_pal(to_integer(a_pra));
        end if;
    end process;

    p_re0 : process(clk)
    begin
        if rising_edge(clk) then
            if m_e0we = '1' then
                r_e0h(to_integer(m_e0wa)) <= m_e0wd(15 downto 8);
                r_e0l(to_integer(m_e0wa)) <= m_e0wd(7 downto 0);
            end if;
            q_e0(15 downto 8) <= r_e0h(to_integer(m_e0ra));
            q_e0(7 downto 0)  <= r_e0l(to_integer(m_e0ra));
        end if;
    end process;

    p_ro0 : process(clk)
    begin
        if rising_edge(clk) then
            if m_o0we = '1' then
                r_o0h(to_integer(m_o0wa)) <= m_o0wd(15 downto 8);
                r_o0l(to_integer(m_o0wa)) <= m_o0wd(7 downto 0);
            end if;
            q_o0(15 downto 8) <= r_o0h(to_integer(m_o0ra));
            q_o0(7 downto 0)  <= r_o0l(to_integer(m_o0ra));
        end if;
    end process;

    p_re1 : process(clk)
    begin
        if rising_edge(clk) then
            if m_e1we = '1' then
                r_e1h(to_integer(m_e1wa)) <= m_e1wd(15 downto 8);
                r_e1l(to_integer(m_e1wa)) <= m_e1wd(7 downto 0);
            end if;
            q_e1(15 downto 8) <= r_e1h(to_integer(m_e1ra));
            q_e1(7 downto 0)  <= r_e1l(to_integer(m_e1ra));
        end if;
    end process;

    p_ro1 : process(clk)
    begin
        if rising_edge(clk) then
            if m_o1we = '1' then
                r_o1h(to_integer(m_o1wa)) <= m_o1wd(15 downto 8);
                r_o1l(to_integer(m_o1wa)) <= m_o1wd(7 downto 0);
            end if;
            q_o1(15 downto 8) <= r_o1h(to_integer(m_o1ra));
            q_o1(7 downto 0)  <= r_o1l(to_integer(m_o1ra));
        end if;
    end process;

    p_rf0 : process(clk)
    begin
        if rising_edge(clk) then
            if m_f0we = '1' then
                r_f0h(to_integer(m_f0wa)) <= m_f0wd(15 downto 8);
                r_f0l(to_integer(m_f0wa)) <= m_f0wd(7 downto 0);
            end if;
            q_f0(15 downto 8) <= r_f0h(to_integer(m_f0ra));
            q_f0(7 downto 0)  <= r_f0l(to_integer(m_f0ra));
        end if;
    end process;

    p_rp0 : process(clk)
    begin
        if rising_edge(clk) then
            if m_p0we = '1' then
                r_p0h(to_integer(m_p0wa)) <= m_p0wd(15 downto 8);
                r_p0l(to_integer(m_p0wa)) <= m_p0wd(7 downto 0);
            end if;
            q_p0(15 downto 8) <= r_p0h(to_integer(m_p0ra));
            q_p0(7 downto 0)  <= r_p0l(to_integer(m_p0ra));
        end if;
    end process;

    p_rf1 : process(clk)
    begin
        if rising_edge(clk) then
            if m_f1we = '1' then
                r_f1h(to_integer(m_f1wa)) <= m_f1wd(15 downto 8);
                r_f1l(to_integer(m_f1wa)) <= m_f1wd(7 downto 0);
            end if;
            q_f1(15 downto 8) <= r_f1h(to_integer(m_f1ra));
            q_f1(7 downto 0)  <= r_f1l(to_integer(m_f1ra));
        end if;
    end process;

    p_rp1 : process(clk)
    begin
        if rising_edge(clk) then
            if m_p1we = '1' then
                r_p1h(to_integer(m_p1wa)) <= m_p1wd(15 downto 8);
                r_p1l(to_integer(m_p1wa)) <= m_p1wd(7 downto 0);
            end if;
            q_p1(15 downto 8) <= r_p1h(to_integer(m_p1ra));
            q_p1(7 downto 0)  <= r_p1l(to_integer(m_p1ra));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The line on show ("tN"): its sums run along the line and are cleared behind the beam. The two lines change
    -- places at pixel 0, so the picture is one line late; the field's first line shows empty ground.
    ---------------------------------------------------------------------------
    d_f  <= d_c(0) & d_m(8 downto 1);
    d_fp <= d_f(8) & d_mp;

    p_show : process(clk)
        variable v_h, v_i : t_w;
        variable v_z : unsigned(15 downto 0);
        variable v_c : signed(14 downto 0);
        variable v_l : signed(20 downto 0);
        variable v_g : unsigned(4 downto 0);
    begin
        if rising_edge(clk) then
            d_go <= d_go(4 downto 0) & g_go;
            d_c  <= d_c + 1;
            d_n0 <= d_c(0);                                              -- not d_c(0), for the multiplier alone
            if d_go(1) = '1' then
                d_c  <= (others => '0');
                d_n0 <= '1';
            end if;
            if g_go = '1' then
                b_sh  <= not b_sh;
                d_l0  <= '0';
                if s_ln = 0 then d_l0 <= '1'; end if;
            end if;
            -- a bin is cleared one address after it was read
            if d_c(1 downto 0) = 3 then
                d_l  <= d_c(10 downto 2);
                d_ok <= '1';
            end if;
            if d_c(1 downto 0) = 1 then
                d_m <= d_c(10 downto 2);
                if d_m(0) = '1' then
                    d_mp  <= d_m(8 downto 1);
                    d_ok2 <= '1';
                end if;
            end if;
            if g_go = '1' or d_go(3 downto 0) /= "0000" then
                d_ok2 <= '0';
            end if;
            if g_go = '1' or d_go(1 downto 0) /= "00" then
                d_ok <= '0';
            end if;

            -- colour: half a 4-pixel bin's step for every 2 pixels
            d_b1 <= d_m(0);
            if b_sh = '0' then v_h := q_f0; v_i := q_p0; else v_h := q_f1; v_i := q_p1; end if;
            if d_b1 = '0' then d_rc <= signed(v_h(13 downto 0)); else d_rc <= signed(v_i(13 downto 0)); end if;
            d_c1 <= d_c2 + resize(d_rc, 15);
            d_c2 <= d_c1;
            if d_go(5 downto 4) /= "00" or d_l0 = '1' then
                d_c1 <= (others => '0');
                d_c2 <= (others => '0');
            end if;
            -- light, t9
            if b_sh = '0' then v_h := q_e0; v_i := q_o0; else v_h := q_e1; v_i := q_o1; end if;
            if (d_c(1) xor d_c(0)) = '1' then d_rl <= unsigned(v_h); else d_rl <= unsigned(v_i); end if;
            if d_go(3 downto 0) /= "0000" or d_l0 = '1' then
                d_sl <= (others => '0');
            elsif d_c(0) = '0' then
                d_sl <= d_sl + d_rl;
            end if;
            -- t10, t11: over 8 it is white, and light and colour are scaled down together
            d_sl1 <= d_sl;
            if d_c(0) = '1' then
                d_wh(1 to 4) <= d_wh(0 to 3);
                d_nc(1 to 4) <= d_nc(0 to 3);
            end if;
            d_wh(0) <= '0';
            d_nc(0) <= '0';
            d_ov  <= d_sl(15) or d_sl(14);
            if d_sl(15 downto 13) /= "000" then d_sf <= "11"; d_wh(0) <= '1';
            elsif d_sl(12) = '1' then d_sf <= "10"; d_wh(0) <= '1';
            elsif d_sl(11) = '1' then d_sf <= "01"; d_wh(0) <= '1';
            else d_sf <= "00"; end if;
            if d_sl(15 downto 1) = 0 then d_nc(0) <= c_prs; end if;
            v_z := d_sl1;
            if d_sf(1) = '1' then v_z := shift_right(v_z, 2); end if;
            if d_sf(0) = '1' then v_z := shift_right(v_z, 1); end if;
            d_s1 <= d_sf;
            d_s2 <= d_s1;
            d_s3 <= d_s2;
            v_c := d_c1;                                                 -- t13 Cb, t14 Cr
            if d_s3(1) = '1' then v_c := shift_right(v_c, 2); end if;
            if d_s3(0) = '1' then v_c := shift_right(v_c, 1); end if;
            d_z <= v_z(10 downto 0) or (10 downto 0 => d_ov);
            d_cx <= v_c;
            if d_cx(14 downto 12) = "000" or d_cx(14 downto 12) = "111" then
                d_ck <= d_cx(12 downto 2);                               -- t15 Cb, t16 Cr
            else
                d_ck <= (10 => d_cx(14), others => not d_cx(14));
            end if;
            if d_c(0) = '0' then
                d_z1 <= d_z;
                d_z2 <= d_z1;                                            -- t15
            end if;
            -- (1 - exp(-z)) / z, t15
            d_g   <= q_cur;
            d_fr  <= d_z(2 downto 0);
            d_fr1 <= d_fr;
            d_gs  <= f_mul(f_s(unsigned(d_g(4 downto 0))), d_fr1);
            d_gi  <= unsigned(d_g(15 downto 5));
            d_gg  <= d_gi - unsigned(d_gs(7 downto 3));
            -- light = z x that, colour = its sum x that
            if d_n0 = '0' then v_g := d_gg(5 downto 1); else v_g := d_gg(10 downto 6); end if;
            d_lp1 <= f_mul(f_s(d_z2), v_g);
            d_lp2 <= d_lp1;
            if d_c(0) = '1' then
                v_l  := resize(d_lp1, 21) + resize(shift_right(d_lp2, 5), 21);
                d_ll <= unsigned(v_l(12 downto 3));                      -- t18
            end if;
            d_cp1 <= f_mul(d_ck, d_gg(6 downto 3));
            d_cp2 <= f_mul(d_ck, d_gg(10 downto 7));
            d_cc  <= resize(shift_right(d_cp1, 4), 16) + resize(d_cp2, 16);
            if d_cc(15 downto 11) = "00000" or d_cc(15 downto 11) = "11111" then
                d_cu <= d_cc(11 downto 2);                               -- t18 Cb, t19 Cr
            else
                d_cu <= (9 => d_cc(15), others => not d_cc(15));
            end if;
            if d_c(0) = '0' then                                         -- t19: Cb, a pixel early
                s_eu <= d_cu xor (9 downto 0 => c_pap);
                if d_nc(4) = '1' then s_eu <= (others => '0'); end if;
            end if;
            if d_c(0) = '1' then                                         -- t20
                s_ey <= (d_ll or (9 downto 0 => d_wh(4))) xor (9 downto 0 => c_pap);
                s_ev <= d_cu xor (9 downto 0 => c_pap);
                if d_nc(4) = '1' then
                    s_ev <= (others => '0');
                end if;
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
            if s_av(C_E) = '1' then                                           -- (outside the line the last pixel stays)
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
            if s_av(C_E + 2) = '0' then                                       -- the first pixel is its own neighbour on the left, as the last is on the right
                s_oy2 <= s_oy0;
                s_ou2 <= s_ou0;
                s_ov2 <= s_ov0;
            else
                s_oy2 <= s_oy1;
                s_ou2 <= s_ou1;
                s_ov2 <= s_ov1;
            end if;

            -- C_E + 4 (inside the program U is Cb and V is Cr; the hardware has them the other way round)
            if s_av(C_LAT - 1) = '1' then
                s_out.y <= std_logic_vector(s_oyf + 64);
                s_out.u <= (not s_ovf(9)) & std_logic_vector(s_ovf(8 downto 0));
                s_out.v <= (not s_ouf(9)) & std_logic_vector(s_ouf(8 downto 0));
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= s_av(C_LAT - 1);
            s_out.field_n <= s_rs_q(2);
            s_out.vsync_n <= s_rs_q(1);
            s_out.hsync_n <= s_rs_q(0);
        end if;
    end process;

    data_out <= s_out;

end architecture;
