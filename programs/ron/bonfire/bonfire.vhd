-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Bonfire
-- Author:              czartroniks
--
-- A fire in three dimensions: a thin glowing sheet in the shape of a flame, torn by rising turbulence, seen from the front. After XorDev's shader
-- "3D Fire" (a hollow cone, its space bent by four sizes of travelling waves, light added up along every ray). With the camera on, the flame's
-- shape is a map of heat that rises from the bright parts of the live picture.
--
-- There is no frame store. The picture is made of cells of 4 x 4 pixels, and every cell is a ray of its own: 17 places along it, one place a clock.
--   where      x and height of the ray are fixed, only the depth changes (the camera is far away)
--   bent       y += wave(z), y += wave(z), x += wave(y), x += wave(y), z += wave(x), z += wave(x): sizes 1, 1/1.75, 1/3, 1/4.5, each with its own
--              speed upwards. What does not change along the ray is worked out once a column, or once a row
--   the sheet  F = distance from the burner's axis - what the flame is wide there
--   light      the shader adds 1 / d over 50 steps. Between two places F is taken as a straight line; then the light of that piece is exactly
--              |P(F2) - P(F1)| / |F2 - F1| with P(F) = F / (e + |F|), so 16 long pieces look like the 50 steps. The front half and the back half are added
--              up apart: their share picks the colour
--   a cell     the logarithm of the light, 16 an octave, and the share in 16 steps
-- Rows of cells are made two ahead of the beam (p_m*, one row = 4 lines of the picture), and drawn as a smooth surface. Light is mixed as logarithms: exposure of red, green, blue,
-- the camera's light, the gain; a table (tanh) makes the three colours of it.
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end); g_go = pixel 0 is at t3, g_avid = t4
--   p_in      input latch (U / V swapped here: inside, U is Cb and V is Cr), field start s_fld, counters
--   p_rlv     two rings in block RAM carry picture, avid and syncs to the last stages
--   p_line    the four lines of a row of cells; how many rows are ready
--   p_row, p_sum, p_heat   the camera's light in cells of 32 x 32 units (60 x 34); a finished row gives off heat, and the heat rises a row a field
--   p_wv*     the waves' tables: two banks, the processor writes the one that is not in use
--   p_mt      the clock of a ray, 0 .. 16, always running; a row starts at clock 15
--   p_col     once a ray: x, the parts of the waves that depend on x only, the heat at that place
--   p_ray     the 17 places: mN = N clocks after the place's number
--   p_log     logarithm, share, into the row store
--   p_get     the row store as a surface: fl (light), wf (share)
--   p_pix     a pixel: exposure, camera, tanh, light and colour, the scene behind the fire
--   p_cpu     a tiny processor: everything that happens once a field, the numbers of every row of cells, and the waves' tables. Its program is in this
--             file, in the lines that start with "--|"; the table r_pm below them is made from those lines
--   p_out     light to luma (white 767), [1 2 1] on Y, U and V, blanking gate, U / V swapped back
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it.   t5  s_x = the pixel's number     C_P  l_y     C_F  fl, wf     C_E  s_ey     C_E + 4 = data_out
-- Units: 326 = 1 of the shader's; a wave's place is 1024 a turn, its table has 256 places and values in halves.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture bonfire of program_top is

    constant C_P   : natural := 19;            -- the stage of l_y
    constant C_F   : natural := 22;            -- the stage of the fire's surface
    constant C_E   : natural := 36;            -- the picture's last stage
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

    -- |a|: one adder
    function f_abs(a : signed) return unsigned is
        variable v : signed(a'length - 1 downto 0);
        variable x : unsigned(a'length - 1 downto 0);
        variable c : unsigned(0 downto 0);
    begin
        v := a;
        c(0) := v(v'high);
        x := unsigned(v) xor (a'length - 1 downto 0 => v(v'high));
        return x + c;
    end function;

    -- a cell's place in the heat map: 34 rows x 64 columns in 11 bits
    function f_la(r, c : unsigned(5 downto 0)) return unsigned is
    begin
        if r(5) = '1' then
            return c(5 downto 1) & "1111" & r(0) & c(0);
        end if;
        return r(4 downto 0) & c;
    end function;

    -- rows' places in the store: 0, 1, 2, 0 ..
    function f_nx(s : unsigned(1 downto 0)) return unsigned is
    begin
        if s(1) = '1' then return "00"; end if;
        return s(0) & not s(0);
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r8   is array (0 to 511)  of std_logic_vector(7 downto 0);
    type t_r8h  is array (0 to 2047) of std_logic_vector(7 downto 0);
    type t_r4   is array (0 to 1023) of std_logic_vector(3 downto 0);
    type t_r16  is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_r16x is array (0 to 511)  of std_logic_vector(15 downto 0);
    constant C_PMA : natural := 9;                                                       -- the processor's memory: 2 ** C_PMA words
    type t_pm   is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);

    -- a wave's table as it is at power-up: i (128 - i), its height h
    function f_wave(h : natural) return t_r8 is
        variable r : t_r8;
        variable v : natural;
    begin
        for i in 0 to 511 loop
            v := (((i mod 128) * (128 - (i mod 128))) * h) / 4096;
            if (i / 128) mod 2 = 1 then
                r(i) := std_logic_vector(to_unsigned((256 - v) mod 256, 8));
            else
                r(i) := std_logic_vector(to_unsigned(v, 8));
            end if;
        end loop;
        return r;
    end function;

    signal r_wa : t_r8 := f_wave(87);                                      -- the waves: bank, place. a, g: size 1
    signal r_wg : t_r8 := f_wave(87);
    signal r_wb : t_r8 := f_wave(50);                                      -- b, c: size 1 / 1.75
    signal r_wc : t_r8 := f_wave(50);
    signal r_wd : t_r8 := f_wave(29);                                      -- d, e: size 1 / 3
    signal r_we : t_r8 := f_wave(29);
    signal r_wf : t_r8 := f_wave(19);                                      -- f: size 1 / 4.5
    signal r_l0, r_l1, r_l2 : t_r8 := (others => (others => '0'));         -- the row store: light
    signal r_hu : t_r4 := (others => (others => '0'));                     -- share, every second column
    signal r_ht : t_r8h := (others => (others => '0'));                    -- the map of heat
    signal r_lv : t_r16 := (others => (others => '0'));                    -- the live picture: light, avid, syncs
    signal r_lc : t_r16 := (others => (others => '0'));                    -- its light and colour once more, 8 bits each, for later
    signal r_ca : t_r16 := (others => (others => '0'));                    -- a heat row's running sums

    -- F / 4 -> P(F), 12 bits signed; its slope there, as one of 16
    signal r_pf : t_r16x := (
        x"F82E", x"F82E", x"F82E", x"F82E", x"F82E", x"F82E", x"F82F", x"F82F", x"F82F", x"F82F", x"F82F", x"F830", x"F830", x"F830", x"F830", x"F830",
        x"F831", x"F831", x"F831", x"F831", x"F831", x"F832", x"F832", x"F832", x"F832", x"F832", x"F833", x"F833", x"F833", x"F833", x"F833", x"F834",
        x"F834", x"F834", x"F834", x"F835", x"F835", x"F835", x"F835", x"F835", x"F836", x"F836", x"F836", x"F836", x"F837", x"F837", x"F837", x"F837",
        x"F838", x"F838", x"F838", x"F838", x"F839", x"F839", x"F839", x"F839", x"F83A", x"F83A", x"F83A", x"F83B", x"F83B", x"F83B", x"F83B", x"F83C",
        x"F83C", x"F83C", x"F83D", x"F83D", x"F83D", x"F83E", x"F83E", x"F83E", x"F83F", x"F83F", x"F83F", x"F840", x"F840", x"F840", x"F841", x"F841",
        x"F841", x"F842", x"F842", x"F842", x"F843", x"F843", x"F843", x"F844", x"F844", x"F845", x"F845", x"F845", x"F846", x"F846", x"F847", x"F847",
        x"F847", x"E848", x"E848", x"E849", x"E849", x"E84A", x"E84A", x"E84B", x"E84B", x"E84C", x"E84C", x"E84C", x"E84D", x"E84D", x"E84E", x"E84E",
        x"E84F", x"E850", x"E850", x"E851", x"E851", x"E852", x"E852", x"E853", x"E853", x"E854", x"E855", x"E855", x"E856", x"E856", x"E857", x"E858",
        x"E858", x"E859", x"E85A", x"E85A", x"E85B", x"E85C", x"E85C", x"E85D", x"E85E", x"E85F", x"E85F", x"E860", x"E861", x"E862", x"E863", x"E863",
        x"E864", x"E865", x"E866", x"E867", x"E868", x"E869", x"E86A", x"E86A", x"E86B", x"E86C", x"E86D", x"E86E", x"E86F", x"E871", x"E872", x"E873",
        x"E874", x"E875", x"E876", x"E877", x"E879", x"E87A", x"E87B", x"E87C", x"E87E", x"E87F", x"E880", x"E882", x"E883", x"E885", x"E886", x"E888",
        x"E889", x"E88B", x"E88C", x"D88E", x"D890", x"D892", x"D893", x"D895", x"D897", x"D899", x"D89B", x"D89D", x"D89F", x"D8A2", x"D8A4", x"D8A6",
        x"D8A9", x"D8AB", x"D8AD", x"D8B0", x"D8B3", x"D8B5", x"D8B8", x"D8BB", x"D8BE", x"D8C1", x"D8C5", x"D8C8", x"D8CB", x"D8CF", x"D8D3", x"D8D6",
        x"D8DA", x"D8DF", x"D8E3", x"D8E7", x"D8EC", x"C8F1", x"C8F6", x"C8FB", x"C900", x"C906", x"C90C", x"C912", x"C919", x"C920", x"C927", x"C92F",
        x"C937", x"C93F", x"C948", x"C951", x"B95B", x"B966", x"B971", x"B97D", x"B98A", x"B998", x"B9A6", x"B9B6", x"B9C7", x"A9DA", x"A9EE", x"AA03",
        x"AA1B", x"AA35", x"AA52", x"9A71", x"9A95", x"9ABC", x"8AE9", x"8B1B", x"8B55", x"7B98", x"6BE7", x"5C44", x"4CB4", x"3D3E", x"2DED", x"1ECF",
        x"0000", x"1131", x"2213", x"32C2", x"434C", x"53BC", x"6419", x"7468", x"84AB", x"84E5", x"8517", x"9544", x"956B", x"958F", x"A5AE", x"A5CB",
        x"A5E5", x"A5FD", x"A612", x"A626", x"B639", x"B64A", x"B65A", x"B668", x"B676", x"B683", x"B68F", x"B69A", x"B6A5", x"C6AF", x"C6B8", x"C6C1",
        x"C6C9", x"C6D1", x"C6D9", x"C6E0", x"C6E7", x"C6EE", x"C6F4", x"C6FA", x"C700", x"C705", x"C70A", x"C70F", x"D714", x"D719", x"D71D", x"D721",
        x"D726", x"D72A", x"D72D", x"D731", x"D735", x"D738", x"D73B", x"D73F", x"D742", x"D745", x"D748", x"D74B", x"D74D", x"D750", x"D753", x"D755",
        x"D757", x"D75A", x"D75C", x"D75E", x"D761", x"D763", x"D765", x"D767", x"D769", x"D76B", x"D76D", x"D76E", x"D770", x"D772", x"E774", x"E775",
        x"E777", x"E778", x"E77A", x"E77B", x"E77D", x"E77E", x"E780", x"E781", x"E782", x"E784", x"E785", x"E786", x"E787", x"E789", x"E78A", x"E78B",
        x"E78C", x"E78D", x"E78E", x"E78F", x"E791", x"E792", x"E793", x"E794", x"E795", x"E796", x"E796", x"E797", x"E798", x"E799", x"E79A", x"E79B",
        x"E79C", x"E79D", x"E79D", x"E79E", x"E79F", x"E7A0", x"E7A1", x"E7A1", x"E7A2", x"E7A3", x"E7A4", x"E7A4", x"E7A5", x"E7A6", x"E7A6", x"E7A7",
        x"E7A8", x"E7A8", x"E7A9", x"E7AA", x"E7AA", x"E7AB", x"E7AB", x"E7AC", x"E7AD", x"E7AD", x"E7AE", x"E7AE", x"E7AF", x"E7AF", x"E7B0", x"E7B0",
        x"E7B1", x"E7B2", x"E7B2", x"E7B3", x"E7B3", x"E7B4", x"E7B4", x"E7B4", x"E7B5", x"E7B5", x"E7B6", x"E7B6", x"E7B7", x"E7B7", x"E7B8", x"E7B8",
        x"F7B9", x"F7B9", x"F7B9", x"F7BA", x"F7BA", x"F7BB", x"F7BB", x"F7BB", x"F7BC", x"F7BC", x"F7BD", x"F7BD", x"F7BD", x"F7BE", x"F7BE", x"F7BE",
        x"F7BF", x"F7BF", x"F7BF", x"F7C0", x"F7C0", x"F7C0", x"F7C1", x"F7C1", x"F7C1", x"F7C2", x"F7C2", x"F7C2", x"F7C3", x"F7C3", x"F7C3", x"F7C4",
        x"F7C4", x"F7C4", x"F7C5", x"F7C5", x"F7C5", x"F7C5", x"F7C6", x"F7C6", x"F7C6", x"F7C7", x"F7C7", x"F7C7", x"F7C7", x"F7C8", x"F7C8", x"F7C8",
        x"F7C8", x"F7C9", x"F7C9", x"F7C9", x"F7C9", x"F7CA", x"F7CA", x"F7CA", x"F7CA", x"F7CB", x"F7CB", x"F7CB", x"F7CB", x"F7CB", x"F7CC", x"F7CC",
        x"F7CC", x"F7CC", x"F7CD", x"F7CD", x"F7CD", x"F7CD", x"F7CD", x"F7CE", x"F7CE", x"F7CE", x"F7CE", x"F7CE", x"F7CF", x"F7CF", x"F7CF", x"F7CF",
        x"F7CF", x"F7D0", x"F7D0", x"F7D0", x"F7D0", x"F7D0", x"F7D1", x"F7D1", x"F7D1", x"F7D1", x"F7D1", x"F7D2", x"F7D2", x"F7D2", x"F7D2", x"F7D2"
    );
    -- n -> KG / n as m (6 bits) / 2 ** s (3 bits)
    signal r_rc : t_r16 := (
        x"0022", x"0022", x"0062", x"0056", x"00A2", x"009B", x"0096", x"0093", x"00E2", x"00DE", x"00DB", x"00D8", x"00D6", x"00D5", x"00D3", x"00D2",
        x"0122", x"0120", x"011E", x"011C", x"011B", x"011A", x"0118", x"0117", x"0116", x"0116", x"0115", x"0114", x"0113", x"0113", x"0112", x"0111",
        x"0162", x"0161", x"0160", x"015F", x"015E", x"015D", x"015C", x"015C", x"015B", x"015A", x"015A", x"0159", x"0158", x"0158", x"0157", x"0157",
        x"0156", x"0156", x"0156", x"0155", x"0155", x"0154", x"0154", x"0154", x"0153", x"0153", x"0153", x"0152", x"0152", x"0152", x"0151", x"0151",
        x"01A2", x"01A1", x"01A1", x"01A0", x"01A0", x"019F", x"019F", x"019E", x"019E", x"019D", x"019D", x"019D", x"019C", x"019C", x"019C", x"019B",
        x"019B", x"019B", x"019A", x"019A", x"019A", x"0199", x"0199", x"0199", x"0198", x"0198", x"0198", x"0198", x"0197", x"0197", x"0197", x"0197",
        x"0196", x"0196", x"0196", x"0196", x"0196", x"0195", x"0195", x"0195", x"0195", x"0194", x"0194", x"0194", x"0194", x"0194", x"0194", x"0193",
        x"0193", x"0193", x"0193", x"0193", x"0193", x"0192", x"0192", x"0192", x"0192", x"0192", x"0192", x"0191", x"0191", x"0191", x"0191", x"0191",
        x"01E2", x"01E1", x"01E1", x"01E1", x"01E1", x"01E0", x"01E0", x"01E0", x"01E0", x"01DF", x"01DF", x"01DF", x"01DF", x"01DF", x"01DE", x"01DE",
        x"01DE", x"01DE", x"01DD", x"01DD", x"01DD", x"01DD", x"01DD", x"01DC", x"01DC", x"01DC", x"01DC", x"01DC", x"01DC", x"01DB", x"01DB", x"01DB",
        x"01DB", x"01DB", x"01DB", x"01DA", x"01DA", x"01DA", x"01DA", x"01DA", x"01DA", x"01D9", x"01D9", x"01D9", x"01D9", x"01D9", x"01D9", x"01D9",
        x"01D8", x"01D8", x"01D8", x"01D8", x"01D8", x"01D8", x"01D8", x"01D8", x"01D7", x"01D7", x"01D7", x"01D7", x"01D7", x"01D7", x"01D7", x"01D7",
        x"01D6", x"01D6", x"01D6", x"01D6", x"01D6", x"01D6", x"01D6", x"01D6", x"01D6", x"01D5", x"01D5", x"01D5", x"01D5", x"01D5", x"01D5", x"01D5",
        x"01D5", x"01D5", x"01D4", x"01D4", x"01D4", x"01D4", x"01D4", x"01D4", x"01D4", x"01D4", x"01D4", x"01D4", x"01D4", x"01D3", x"01D3", x"01D3",
        x"01D3", x"01D3", x"01D3", x"01D3", x"01D3", x"01D3", x"01D3", x"01D3", x"01D3", x"01D2", x"01D2", x"01D2", x"01D2", x"01D2", x"01D2", x"01D2",
        x"01D2", x"01D2", x"01D2", x"01D2", x"01D2", x"01D2", x"01D1", x"01D1", x"01D1", x"01D1", x"01D1", x"01D1", x"01D1", x"01D1", x"01D1", x"01D1"
    );
    -- brightness as a logarithm, 32 an octave, 1 = 320 -> 255 tanh
    signal r_t0 : t_r8 := (
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01",
        x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"02",
        x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"03", x"03", x"03", x"03", x"03", x"03", x"03", x"03", x"03", x"03", x"03", x"03", x"03", x"03", x"03", x"03", x"04", x"04", x"04", x"04", x"04",
        x"04", x"04", x"04", x"04", x"04", x"04", x"05", x"05", x"05", x"05", x"05", x"05", x"05", x"05", x"05", x"06", x"06", x"06", x"06", x"06", x"06", x"06", x"06", x"07", x"07", x"07", x"07", x"07", x"07", x"07", x"08", x"08",
        x"08", x"08", x"08", x"09", x"09", x"09", x"09", x"09", x"09", x"0A", x"0A", x"0A", x"0A", x"0B", x"0B", x"0B", x"0B", x"0C", x"0C", x"0C", x"0C", x"0D", x"0D", x"0D", x"0D", x"0E", x"0E", x"0E", x"0F", x"0F", x"0F", x"10",
        x"10", x"10", x"11", x"11", x"11", x"12", x"12", x"13", x"13", x"13", x"14", x"14", x"15", x"15", x"16", x"16", x"16", x"17", x"17", x"18", x"19", x"19", x"1A", x"1A", x"1B", x"1B", x"1C", x"1C", x"1D", x"1E", x"1E", x"1F",
        x"20", x"20", x"21", x"22", x"23", x"23", x"24", x"25", x"26", x"26", x"27", x"28", x"29", x"2A", x"2B", x"2C", x"2D", x"2E", x"2F", x"30", x"31", x"32", x"33", x"34", x"35", x"36", x"37", x"38", x"39", x"3B", x"3C", x"3D",
        x"3E", x"40", x"41", x"42", x"44", x"45", x"47", x"48", x"4A", x"4B", x"4D", x"4E", x"50", x"52", x"53", x"55", x"57", x"58", x"5A", x"5C", x"5E", x"60", x"61", x"63", x"65", x"67", x"69", x"6B", x"6D", x"6F", x"72", x"74",
        x"76", x"78", x"7A", x"7C", x"7F", x"81", x"83", x"86", x"88", x"8A", x"8D", x"8F", x"92", x"94", x"96", x"99", x"9B", x"9E", x"A0", x"A3", x"A5", x"A8", x"AA", x"AD", x"AF", x"B1", x"B4", x"B6", x"B9", x"BB", x"BE", x"C0",
        x"C2", x"C5", x"C7", x"C9", x"CB", x"CD", x"D0", x"D2", x"D4", x"D6", x"D8", x"DA", x"DC", x"DD", x"DF", x"E1", x"E3", x"E4", x"E6", x"E7", x"E9", x"EA", x"EB", x"ED", x"EE", x"EF", x"F0", x"F1", x"F2", x"F3", x"F4", x"F5",
        x"F6", x"F7", x"F7", x"F8", x"F9", x"F9", x"FA", x"FA", x"FB", x"FB", x"FB", x"FC", x"FC", x"FC", x"FD", x"FD", x"FD", x"FD", x"FE", x"FE", x"FE", x"FE", x"FE", x"FE", x"FE", x"FE", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF"
    );
    signal r_t1 : t_r8 := (
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01",
        x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"02",
        x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"03", x"03", x"03", x"03", x"03", x"03", x"03", x"03", x"03", x"03", x"03", x"03", x"03", x"03", x"03", x"03", x"04", x"04", x"04", x"04", x"04",
        x"04", x"04", x"04", x"04", x"04", x"04", x"05", x"05", x"05", x"05", x"05", x"05", x"05", x"05", x"05", x"06", x"06", x"06", x"06", x"06", x"06", x"06", x"06", x"07", x"07", x"07", x"07", x"07", x"07", x"07", x"08", x"08",
        x"08", x"08", x"08", x"09", x"09", x"09", x"09", x"09", x"09", x"0A", x"0A", x"0A", x"0A", x"0B", x"0B", x"0B", x"0B", x"0C", x"0C", x"0C", x"0C", x"0D", x"0D", x"0D", x"0D", x"0E", x"0E", x"0E", x"0F", x"0F", x"0F", x"10",
        x"10", x"10", x"11", x"11", x"11", x"12", x"12", x"13", x"13", x"13", x"14", x"14", x"15", x"15", x"16", x"16", x"16", x"17", x"17", x"18", x"19", x"19", x"1A", x"1A", x"1B", x"1B", x"1C", x"1C", x"1D", x"1E", x"1E", x"1F",
        x"20", x"20", x"21", x"22", x"23", x"23", x"24", x"25", x"26", x"26", x"27", x"28", x"29", x"2A", x"2B", x"2C", x"2D", x"2E", x"2F", x"30", x"31", x"32", x"33", x"34", x"35", x"36", x"37", x"38", x"39", x"3B", x"3C", x"3D",
        x"3E", x"40", x"41", x"42", x"44", x"45", x"47", x"48", x"4A", x"4B", x"4D", x"4E", x"50", x"52", x"53", x"55", x"57", x"58", x"5A", x"5C", x"5E", x"60", x"61", x"63", x"65", x"67", x"69", x"6B", x"6D", x"6F", x"72", x"74",
        x"76", x"78", x"7A", x"7C", x"7F", x"81", x"83", x"86", x"88", x"8A", x"8D", x"8F", x"92", x"94", x"96", x"99", x"9B", x"9E", x"A0", x"A3", x"A5", x"A8", x"AA", x"AD", x"AF", x"B1", x"B4", x"B6", x"B9", x"BB", x"BE", x"C0",
        x"C2", x"C5", x"C7", x"C9", x"CB", x"CD", x"D0", x"D2", x"D4", x"D6", x"D8", x"DA", x"DC", x"DD", x"DF", x"E1", x"E3", x"E4", x"E6", x"E7", x"E9", x"EA", x"EB", x"ED", x"EE", x"EF", x"F0", x"F1", x"F2", x"F3", x"F4", x"F5",
        x"F6", x"F7", x"F7", x"F8", x"F9", x"F9", x"FA", x"FA", x"FB", x"FB", x"FB", x"FC", x"FC", x"FC", x"FD", x"FD", x"FD", x"FD", x"FE", x"FE", x"FE", x"FE", x"FE", x"FE", x"FE", x"FE", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF"
    );
    signal r_t2 : t_r8 := (
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01",
        x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"02",
        x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"02", x"03", x"03", x"03", x"03", x"03", x"03", x"03", x"03", x"03", x"03", x"03", x"03", x"03", x"03", x"03", x"03", x"04", x"04", x"04", x"04", x"04",
        x"04", x"04", x"04", x"04", x"04", x"04", x"05", x"05", x"05", x"05", x"05", x"05", x"05", x"05", x"05", x"06", x"06", x"06", x"06", x"06", x"06", x"06", x"06", x"07", x"07", x"07", x"07", x"07", x"07", x"07", x"08", x"08",
        x"08", x"08", x"08", x"09", x"09", x"09", x"09", x"09", x"09", x"0A", x"0A", x"0A", x"0A", x"0B", x"0B", x"0B", x"0B", x"0C", x"0C", x"0C", x"0C", x"0D", x"0D", x"0D", x"0D", x"0E", x"0E", x"0E", x"0F", x"0F", x"0F", x"10",
        x"10", x"10", x"11", x"11", x"11", x"12", x"12", x"13", x"13", x"13", x"14", x"14", x"15", x"15", x"16", x"16", x"16", x"17", x"17", x"18", x"19", x"19", x"1A", x"1A", x"1B", x"1B", x"1C", x"1C", x"1D", x"1E", x"1E", x"1F",
        x"20", x"20", x"21", x"22", x"23", x"23", x"24", x"25", x"26", x"26", x"27", x"28", x"29", x"2A", x"2B", x"2C", x"2D", x"2E", x"2F", x"30", x"31", x"32", x"33", x"34", x"35", x"36", x"37", x"38", x"39", x"3B", x"3C", x"3D",
        x"3E", x"40", x"41", x"42", x"44", x"45", x"47", x"48", x"4A", x"4B", x"4D", x"4E", x"50", x"52", x"53", x"55", x"57", x"58", x"5A", x"5C", x"5E", x"60", x"61", x"63", x"65", x"67", x"69", x"6B", x"6D", x"6F", x"72", x"74",
        x"76", x"78", x"7A", x"7C", x"7F", x"81", x"83", x"86", x"88", x"8A", x"8D", x"8F", x"92", x"94", x"96", x"99", x"9B", x"9E", x"A0", x"A3", x"A5", x"A8", x"AA", x"AD", x"AF", x"B1", x"B4", x"B6", x"B9", x"BB", x"BE", x"C0",
        x"C2", x"C5", x"C7", x"C9", x"CB", x"CD", x"D0", x"D2", x"D4", x"D6", x"D8", x"DA", x"DC", x"DD", x"DF", x"E1", x"E3", x"E4", x"E6", x"E7", x"E9", x"EA", x"EB", x"ED", x"EE", x"EF", x"F0", x"F1", x"F2", x"F3", x"F4", x"F5",
        x"F6", x"F7", x"F7", x"F8", x"F9", x"F9", x"FA", x"FA", x"FB", x"FB", x"FB", x"FC", x"FC", x"FC", x"FD", x"FD", x"FD", x"FD", x"FE", x"FE", x"FE", x"FE", x"FE", x"FE", x"FE", x"FE", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF"
    );
    type t_dl is array (0 to 15) of natural;
    constant C_DL : t_dl := (359, 260, 197, 154, 124, 102, 85, 72, 54, 37, 25, 14, 7, 3, 1, 0);                                      -- the slopes

    ---------------------------------------------------------------------------
    -- The processor's program. Assembled by cpu31.py (its rules are in SUMMARY.md)
    ---------------------------------------------------------------------------
    --| .in  k 0                 ; K1 .. K6, -, P12: 0 .. 32736
    --| .in  s7 8                ; the switches, each as a sign
    --| .in  s8 9
    --| .in  s9 10
    --| .in  ok 11               ; sign: the next row may be handed over
    --| .in  hi 12               ; the brightest and the darkest cell of the last field (x 32)
    --| .in  lo 13
    --| .in  osc 14              ; S11 as a sign
    --| .in  s10 15
    --| .in  dg 16               ; by timing: 32768 / rows; half the columns x 128; step across; rows of heat cells a row (/256); sign: 24 .. 30 fields a second
    --| .in  hf 17               ; (negative)
    --| .in  cx 18
    --| .in  hd 19
    --| .in  slow 20
    --| .out x 8 4
    --| .out par 8 2
    --| .out go 8 1
    --| .out td 7 2
    --| .out bk 7 1
    --| 
    --| start:  ld   ti                  ; the wave tables written during the last field are finished: they come into use
    --|         sub  c128
    --|         jn   st1
    --|         ld   bank
    --|         add  one
    --|         st   bank
    --| st1:    ld   bank
    --|         st   >bk
    --|         ld   zero
    --|         st   ti
    --|         st   tp
    --|         ld   c127
    --|         st   tdd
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
    --|         ld   xv
    --|         sub  one
    --|         jp   hold
    --|         ld   h+4                 ; K5 goes round (65536 = once): the short way
    --|         add  h+4
    --|         sub  hue
    --|         st   t0
    --|         ld   t0
    --|         shr  3
    --|         add  hue
    --|         st   hue
    --| 
    --| ; K4 Speed: .08 + 1.9 K^2 of the shader's (16384 = 1); eight phases
    --|         ld   e+3
    --|         mulq e+3
    --|         mulq c31000
    --|         add  c1300
    --|         st   t0
    --|         ld   <slow
    --|         jp   sp1
    --|         ld   t0
    --|         add  t0
    --|         st   t0
    --| sp1:    ld   c7
    --| sp2:    st   xv
    --|         st   >x
    --|         ld   t0
    --|         mul  inc[x]
    --|         add  ph[x]
    --|         st   ph[x]
    --|         shr  8
    --|         st   out+24[x]
    --|         ld   xv
    --|         sub  one
    --|         jp   sp2
    --| 
    --| ; K2 Turbulence: .45 .. 1.6 (32767 = 1.6)
    --|         ld   e+1
    --|         mulq c23592
    --|         add  c9175
    --|         st   amp
    --| ; K1 Size: the picture's half height, 9 .. 2.6 units (d2 = the whole in 1/326)
    --|         ld   e
    --|         mulq c16692
    --|         st   t0
    --|         ld   c23472
    --|         sub  t0
    --|         st   dxb
    --|         shr  2
    --|         st   d2
    --|         ld   dxb
    --|         mulq <cx
    --|         st   dxb
    --| ; P12 Blaze: the burner's half width 36 (b - .25)^2, its height .2 + .9 b, from .7 on 2.5 more
    --|         ld   e+7
    --|         sub  c8192
    --|         jp   wl1
    --|         ld   zero
    --| wl1:    st   t0
    --|         mulq t0
    --|         mulq c11736
    --|         st   wall
    --|         ld   e+7
    --|         mulq c293
    --|         add  c65
    --|         st   h0
    --|         ld   e+7
    --|         sub  c22938
    --|         jn   hb1
    --|         mulq c2400
    --|         add  h0
    --|         st   h0
    --| hb1:
    --| ; K6. Osc: how hot the fire burns. Video: how much of it is the camera; the fire on the floor sinks as it comes up
    --|         ld   zero
    --|         st   out+10
    --|         st   out+11
    --|         ld   <osc
    --|         jn   os1
    --|         ld   e+5
    --|         mulq c1304
    --|         st   t0
    --|         ld   h0
    --|         sub  t0
    --|         st   h0
    --|         ld   e+5
    --|         mulq c10
    --|         st   out+10
    --|         ld   e+5
    --|         mulq c14
    --|         st   out+11
    --|         ld   cgv
    --|         jmp  os2
    --| os1:    ld   e+5
    --|         mulq c102
    --|         sub  c102
    --| os2:    st   t0
    --|         ld   <s9
    --|         jn   os3
    --|         ld   t0
    --|         add  cg2
    --|         jmp  os4
    --| os3:    ld   t0
    --|         add  cg4
    --| os4:    st   out+9
    --|         ld   e+5
    --|         shr  7
    --|         st   out+14
    --|         ld   e                   ; a row of the camera's fire loses 20 .. 6
    --|         mulq c14
    --|         st   t0
    --|         ld   c20
    --|         sub  t0
    --|         st   out+15
    --| ; K3 Wind: the lean, with a slow gust; S10 Mirror: how far out the flames stand
    --|         ld   e+2
    --|         shr  13
    --|         st   out+22
    --|         ld   e+2
    --|         sub  c16384
    --|         st   t0
    --|         shr  2
    --|         st   w16
    --|         ld   t0
    --|         shr  4
    --|         add  w16
    --|         st   w16
    --|         ld   ph+5
    --|         jp   gu1
    --|         st   t0
    --|         ld   zero
    --|         sub  t0
    --| gu1:    sub  c16384
    --|         shr  4
    --|         add  w16
    --|         st   w16
    --|         ld   zero
    --|         st   off
    --|         ld   <s10
    --|         jp   mi1
    --|         ld   d2
    --|         mulq c9011
    --|         st   off
    --| mi1:
    --| ; the scene's levels, eased, and the floor: how bright a thing must be to burn
    --|         ld   <hi
    --|         sub  lvh
    --|         shr  3
    --|         add  lvh
    --|         st   lvh
    --|         ld   <lo
    --|         sub  lvl
    --|         shr  3
    --|         add  lvl
    --|         st   lvl
    --|         ld   lvh
    --|         sub  lvl
    --|         sub  c5600
    --|         jp   rg1
    --|         ld   zero
    --| rg1:    add  c5600
    --|         st   rng
    --|         ld   g16                 ; 1 / range, found by trying
    --|         mul  rng
    --|         st   t0
    --|         ld   c1800
    --|         sub  t0
    --|         st   t0
    --|         add  t0
    --|         add  g16
    --|         st   g16
    --|         shr  8
    --|         st   out+13
    --|         ld   e+7
    --|         mulq c31130
    --|         add  c1638
    --|         mulq rng
    --|         st   t0
    --|         ld   lvh
    --|         sub  t0
    --|         shr  5
    --|         st   out+12
    --| 
    --| ; K5 Colour: exposure of red, green, blue in the front and in the back half of the flame: log2, 27/32 - 250/32 (distance on the wheel)^2
    --|         ld   c5
    --| co1:    st   xv
    --|         st   >x
    --|         ld   hue
    --|         add  pof[x]
    --|         st   t0
    --|         ld   t0
    --|         jp   co2
    --|         ld   zero
    --|         sub  t0
    --| co2:    shr  1
    --|         st   t0
    --|         mulq t0
    --|         mul  c2000
    --|         st   t0
    --|         ld   c27
    --|         sub  t0
    --|         st   out+16[x]
    --|         ld   xv
    --|         sub  one
    --|         jp   co1
    --|         ld   out+19
    --|         sub  out+16
    --|         st   out+19
    --|         ld   out+20
    --|         sub  out+17
    --|         st   out+20
    --|         ld   out+21
    --|         sub  out+18
    --|         st   out+21
    --| 
    --|         ld   c31
    --| ou1:    st   xv
    --|         st   >x
    --|         ld   out[x]
    --|         st   >par
    --|         ld   xv
    --|         sub  one
    --|         jp   ou1
    --|         ld   full
    --|         st   g
    --|         ld   cm84
    --|         st   hr
    --| 
    --| ; a row of the fire: g = its height in the picture (32767 = top)
    --| row:    ld   g
    --|         st   gg
    --|         ld   <s7                 ; S7 Both: the ceiling is a floor too
    --|         jp   ro1
    --|         ld   full
    --|         sub  g
    --|         st   t0
    --|         sub  g
    --|         jp   ro1
    --|         ld   t0
    --|         st   gg
    --| ro1:    ld   gg
    --|         mulq d2
    --|         sub  c1304
    --|         st   out
    --|         shr  2
    --|         st   t0
    --|         shr  2
    --|         add  t0
    --|         st   t0
    --|         ld   h0
    --|         sub  t0
    --|         sub  c520
    --|         jn   ro4
    --|         ld   zero
    --| ro4:    add  c520
    --|         st   out+4
    --|         ld   gg
    --|         mulq wall
    --|         mulq c16692
    --|         st   t0
    --|         ld   wall
    --|         sub  t0
    --|         st   out+8
    --|         ld   ph+7
    --|         shr  6
    --|         add  out
    --|         st   out+7
    --|         ld   full
    --|         sub  gg
    --|         st   t0
    --|         mulq t0
    --|         shr  1
    --|         add  c16383
    --|         mulq dxb
    --|         st   out+1
    --|         mul  <hf
    --|         st   t0
    --|         add  t0
    --|         st   out+2
    --|         ld   gg
    --|         mulq gg
    --|         mulq w16
    --|         st   t0
    --|         ld   zero
    --|         sub  t0
    --|         sub  off
    --|         st   out+3
    --|         ld   gg
    --|         mul  c19
    --|         st   t0
    --|         ld   c2
    --|         sub  t0
    --|         st   out+5
    --|         ld   hr
    --|         jp   ro2
    --|         ld   zero
    --| ro2:    shr  4
    --|         st   out+6
    --|         ld   hr
    --|         add  <hd
    --|         st   hr
    --|         ld   g
    --|         sub  <dg
    --|         jp   ro3
    --|         ld   zero
    --| ro3:    st   g
    --| 
    --| ; until it is wanted: the wave tables, one place at a time. tp = i (128 - i)
    --| wait:   ld   <ok
    --|         jn   send
    --|         ld   ti
    --|         sub  c128
    --|         jp   wait
    --|         ld   tp
    --|         st   tv
    --|         ld   <s8                 ; S8 Shards: four times as steep, cut off
    --|         jp   ta1
    --|         ld   tp
    --|         add  tp
    --|         add  tp
    --|         add  tp
    --|         sub  c4096
    --|         jn   ta2
    --|         ld   zero
    --| ta2:    add  c4096
    --|         st   tv
    --| ta1:    ld   tv
    --|         mulq amp
    --|         st   tv
    --|         mul  c2032
    --|         st   >td
    --|         ld   tv
    --|         mul  c1193
    --|         st   >td
    --|         ld   tv
    --|         mul  c695
    --|         st   >td
    --|         ld   tv
    --|         mul  c464
    --|         st   >td
    --|         ld   tp
    --|         add  tdd
    --|         st   tp
    --|         ld   tdd
    --|         sub  c2
    --|         st   tdd
    --|         ld   ti
    --|         add  one
    --|         st   ti
    --|         jmp  wait
    --| 
    --| send:   ld   c8
    --| se1:    st   xv
    --|         st   >x
    --|         ld   out[x]
    --|         st   >par
    --|         ld   xv
    --|         sub  one
    --|         jp   se1
    --|         st   >go
    --|         jmp  row
    --| 
    --| .data
    --| c128:   128
    --| one:    1
    --| zero:   0
    --| tp:     0
    --| c127:   127
    --| tdd:    0
    --| c7:     7
    --| xv:     0
    --| c256:   256
    --| hue:    0
    --| t0:     0
    --| c31000: 31000
    --| c1300:  1300
    --| .align 32
    --| out:    0, 0, 0, 0, 0, 0, 0, 0
    --|         0, 0, 0, 0, 0, 0, 0, 0
    --|         0, 0, 0, 0, 0, 0, 0, 0
    --|         0, 0, 0, 0, 0, 0, 0, 0
    --| h:      20288, 17664, 16384, 18016, 0, 32736, 0, 19648
    --| e:      20288, 17664, 16384, 18016, 0, 32736, 0, 19648
    --| inc:    -1391, -24336, -2434, -32767, 624, -904, 1460, -13908
    --| ph:     26624, 16384, 16384, 16384, 0, 10430, 20861, 16384
    --| pof:    5200, -15500, 28000, 600, -19700, 24000
    --| bank:   0
    --| ti:     0
    --| c23592: 23592
    --| c9175:  9175
    --| amp:    20000
    --| c16692: 16692
    --| c23472: 23472
    --| dxb:    0
    --| d2:     0
    --| c8192:  8192
    --| c11736: 11736
    --| wall:   0
    --| c293:   293
    --| c65:    65
    --| h0:     0
    --| c22938: 22938
    --| c2400:  2400
    --| c1304:  1304
    --| c10:    10
    --| c14:    14
    --| cgv:    -24
    --| c102:   102
    --| cg2:    -384
    --| cg4:    -1111
    --| c20:    20
    --| c16384: 16384
    --| w16:    0
    --| off:    0
    --| c9011:  9011
    --| lvh:    28000
    --| lvl:    2000
    --| c5600:  5600
    --| rng:    0
    --| g16:    5000
    --| c1800:  1800
    --| c31130: 31130
    --| c1638:  1638
    --| c5:     5
    --| c2000:  2000
    --| c27:    27
    --| c31:    31
    --| full:   32767
    --| g:      0
    --| cm84:   -84
    --| hr:     0
    --| gg:     0
    --| c520:   520
    --| c16383: 16383
    --| c19:    19
    --| c2:     2
    --| tv:     0
    --| c4096:  4096
    --| c2032:  2032
    --| c1193:  1193
    --| c695:   695
    --| c464:   464
    --| c8:     8
    signal r_pm : t_pm := (
        -- <<< made from the program above
        x"01C7",  -- 000 start  ld   ti                  ; the wave tables written during the last field are finished: they come into use
        x"3173",  -- 001        sub  c128
        x"D006",  -- 002        jn   st1
        x"01C6",  -- 003        ld   bank
        x"1174",  -- 004        add  one
        x"81C6",  -- 005        st   bank
        x"01C6",  -- 006 st1    ld   bank
        x"8282",  -- 007        st   >bk
        x"0175",  -- 008        ld   zero
        x"81C7",  -- 009        st   ti
        x"8176",  -- 010        st   tp
        x"0177",  -- 011        ld   c127
        x"8178",  -- 012        st   tdd
        x"0179",  -- 013        ld   c7
        x"817A",  -- 014 hold   st   xv
        x"8310",  -- 015        st   >x
        x"0E00",  -- 016        ld   <k[x]
        x"3DA0",  -- 017        sub  h[x]
        x"3173",  -- 018        sub  c128
        x"E016",  -- 019        jp   ho1
        x"117B",  -- 020        add  c256
        x"E018",  -- 021        jp   ho2
        x"0E00",  -- 022 ho1    ld   <k[x]
        x"8DA0",  -- 023        st   h[x]
        x"0DA0",  -- 024 ho2    ld   h[x]
        x"3DA8",  -- 025        sub  e[x]
        x"5006",  -- 026        shr  3
        x"1DA8",  -- 027        add  e[x]
        x"8DA8",  -- 028        st   e[x]
        x"017A",  -- 029        ld   xv
        x"3174",  -- 030        sub  one
        x"E00E",  -- 031        jp   hold
        x"01A4",  -- 032        ld   h+4                 ; K5 goes round (65536 = once): the short way
        x"11A4",  -- 033        add  h+4
        x"317C",  -- 034        sub  hue
        x"817D",  -- 035        st   t0
        x"017D",  -- 036        ld   t0
        x"5006",  -- 037        shr  3
        x"117C",  -- 038        add  hue
        x"817C",  -- 039        st   hue
        x"01AB",  -- 040        ld   e+3
        x"61AB",  -- 041        mulq e+3
        x"617E",  -- 042        mulq c31000
        x"117F",  -- 043        add  c1300
        x"817D",  -- 044        st   t0
        x"0214",  -- 045        ld   <slow
        x"E032",  -- 046        jp   sp1
        x"017D",  -- 047        ld   t0
        x"117D",  -- 048        add  t0
        x"817D",  -- 049        st   t0
        x"0179",  -- 050 sp1    ld   c7
        x"817A",  -- 051 sp2    st   xv
        x"8310",  -- 052        st   >x
        x"017D",  -- 053        ld   t0
        x"4DB0",  -- 054        mul  inc[x]
        x"1DB8",  -- 055        add  ph[x]
        x"8DB8",  -- 056        st   ph[x]
        x"5010",  -- 057        shr  8
        x"8D98",  -- 058        st   out+24[x]
        x"017A",  -- 059        ld   xv
        x"3174",  -- 060        sub  one
        x"E033",  -- 061        jp   sp2
        x"01A9",  -- 062        ld   e+1
        x"61C8",  -- 063        mulq c23592
        x"11C9",  -- 064        add  c9175
        x"81CA",  -- 065        st   amp
        x"01A8",  -- 066        ld   e
        x"61CB",  -- 067        mulq c16692
        x"817D",  -- 068        st   t0
        x"01CC",  -- 069        ld   c23472
        x"317D",  -- 070        sub  t0
        x"81CD",  -- 071        st   dxb
        x"5004",  -- 072        shr  2
        x"81CE",  -- 073        st   d2
        x"01CD",  -- 074        ld   dxb
        x"6212",  -- 075        mulq <cx
        x"81CD",  -- 076        st   dxb
        x"01AF",  -- 077        ld   e+7
        x"31CF",  -- 078        sub  c8192
        x"E051",  -- 079        jp   wl1
        x"0175",  -- 080        ld   zero
        x"817D",  -- 081 wl1    st   t0
        x"617D",  -- 082        mulq t0
        x"61D0",  -- 083        mulq c11736
        x"81D1",  -- 084        st   wall
        x"01AF",  -- 085        ld   e+7
        x"61D2",  -- 086        mulq c293
        x"11D3",  -- 087        add  c65
        x"81D4",  -- 088        st   h0
        x"01AF",  -- 089        ld   e+7
        x"31D5",  -- 090        sub  c22938
        x"D05F",  -- 091        jn   hb1
        x"61D6",  -- 092        mulq c2400
        x"11D4",  -- 093        add  h0
        x"81D4",  -- 094        st   h0
        x"0175",  -- 095 hb1    ld   zero
        x"818A",  -- 096        st   out+10
        x"818B",  -- 097        st   out+11
        x"020E",  -- 098        ld   <osc
        x"D072",  -- 099        jn   os1
        x"01AD",  -- 100        ld   e+5
        x"61D7",  -- 101        mulq c1304
        x"817D",  -- 102        st   t0
        x"01D4",  -- 103        ld   h0
        x"317D",  -- 104        sub  t0
        x"81D4",  -- 105        st   h0
        x"01AD",  -- 106        ld   e+5
        x"61D8",  -- 107        mulq c10
        x"818A",  -- 108        st   out+10
        x"01AD",  -- 109        ld   e+5
        x"61D9",  -- 110        mulq c14
        x"818B",  -- 111        st   out+11
        x"01DA",  -- 112        ld   cgv
        x"C075",  -- 113        jmp  os2
        x"01AD",  -- 114 os1    ld   e+5
        x"61DB",  -- 115        mulq c102
        x"31DB",  -- 116        sub  c102
        x"817D",  -- 117 os2    st   t0
        x"020A",  -- 118        ld   <s9
        x"D07B",  -- 119        jn   os3
        x"017D",  -- 120        ld   t0
        x"11DC",  -- 121        add  cg2
        x"C07D",  -- 122        jmp  os4
        x"017D",  -- 123 os3    ld   t0
        x"11DD",  -- 124        add  cg4
        x"8189",  -- 125 os4    st   out+9
        x"01AD",  -- 126        ld   e+5
        x"500E",  -- 127        shr  7
        x"818E",  -- 128        st   out+14
        x"01A8",  -- 129        ld   e                   ; a row of the camera's fire loses 20 .. 6
        x"61D9",  -- 130        mulq c14
        x"817D",  -- 131        st   t0
        x"01DE",  -- 132        ld   c20
        x"317D",  -- 133        sub  t0
        x"818F",  -- 134        st   out+15
        x"01AA",  -- 135        ld   e+2
        x"501A",  -- 136        shr  13
        x"8196",  -- 137        st   out+22
        x"01AA",  -- 138        ld   e+2
        x"31DF",  -- 139        sub  c16384
        x"817D",  -- 140        st   t0
        x"5004",  -- 141        shr  2
        x"81E0",  -- 142        st   w16
        x"017D",  -- 143        ld   t0
        x"5008",  -- 144        shr  4
        x"11E0",  -- 145        add  w16
        x"81E0",  -- 146        st   w16
        x"01BD",  -- 147        ld   ph+5
        x"E098",  -- 148        jp   gu1
        x"817D",  -- 149        st   t0
        x"0175",  -- 150        ld   zero
        x"317D",  -- 151        sub  t0
        x"31DF",  -- 152 gu1    sub  c16384
        x"5008",  -- 153        shr  4
        x"11E0",  -- 154        add  w16
        x"81E0",  -- 155        st   w16
        x"0175",  -- 156        ld   zero
        x"81E1",  -- 157        st   off
        x"020F",  -- 158        ld   <s10
        x"E0A3",  -- 159        jp   mi1
        x"01CE",  -- 160        ld   d2
        x"61E2",  -- 161        mulq c9011
        x"81E1",  -- 162        st   off
        x"020C",  -- 163 mi1    ld   <hi
        x"31E3",  -- 164        sub  lvh
        x"5006",  -- 165        shr  3
        x"11E3",  -- 166        add  lvh
        x"81E3",  -- 167        st   lvh
        x"020D",  -- 168        ld   <lo
        x"31E4",  -- 169        sub  lvl
        x"5006",  -- 170        shr  3
        x"11E4",  -- 171        add  lvl
        x"81E4",  -- 172        st   lvl
        x"01E3",  -- 173        ld   lvh
        x"31E4",  -- 174        sub  lvl
        x"31E5",  -- 175        sub  c5600
        x"E0B2",  -- 176        jp   rg1
        x"0175",  -- 177        ld   zero
        x"11E5",  -- 178 rg1    add  c5600
        x"81E6",  -- 179        st   rng
        x"01E7",  -- 180        ld   g16                 ; 1 / range, found by trying
        x"41E6",  -- 181        mul  rng
        x"817D",  -- 182        st   t0
        x"01E8",  -- 183        ld   c1800
        x"317D",  -- 184        sub  t0
        x"817D",  -- 185        st   t0
        x"117D",  -- 186        add  t0
        x"11E7",  -- 187        add  g16
        x"81E7",  -- 188        st   g16
        x"5010",  -- 189        shr  8
        x"818D",  -- 190        st   out+13
        x"01AF",  -- 191        ld   e+7
        x"61E9",  -- 192        mulq c31130
        x"11EA",  -- 193        add  c1638
        x"61E6",  -- 194        mulq rng
        x"817D",  -- 195        st   t0
        x"01E3",  -- 196        ld   lvh
        x"317D",  -- 197        sub  t0
        x"500A",  -- 198        shr  5
        x"818C",  -- 199        st   out+12
        x"01EB",  -- 200        ld   c5
        x"817A",  -- 201 co1    st   xv
        x"8310",  -- 202        st   >x
        x"017C",  -- 203        ld   hue
        x"1DC0",  -- 204        add  pof[x]
        x"817D",  -- 205        st   t0
        x"017D",  -- 206        ld   t0
        x"E0D2",  -- 207        jp   co2
        x"0175",  -- 208        ld   zero
        x"317D",  -- 209        sub  t0
        x"5002",  -- 210 co2    shr  1
        x"817D",  -- 211        st   t0
        x"617D",  -- 212        mulq t0
        x"41EC",  -- 213        mul  c2000
        x"817D",  -- 214        st   t0
        x"01ED",  -- 215        ld   c27
        x"317D",  -- 216        sub  t0
        x"8D90",  -- 217        st   out+16[x]
        x"017A",  -- 218        ld   xv
        x"3174",  -- 219        sub  one
        x"E0C9",  -- 220        jp   co1
        x"0193",  -- 221        ld   out+19
        x"3190",  -- 222        sub  out+16
        x"8193",  -- 223        st   out+19
        x"0194",  -- 224        ld   out+20
        x"3191",  -- 225        sub  out+17
        x"8194",  -- 226        st   out+20
        x"0195",  -- 227        ld   out+21
        x"3192",  -- 228        sub  out+18
        x"8195",  -- 229        st   out+21
        x"01EE",  -- 230        ld   c31
        x"817A",  -- 231 ou1    st   xv
        x"8310",  -- 232        st   >x
        x"0D80",  -- 233        ld   out[x]
        x"8304",  -- 234        st   >par
        x"017A",  -- 235        ld   xv
        x"3174",  -- 236        sub  one
        x"E0E7",  -- 237        jp   ou1
        x"01EF",  -- 238        ld   full
        x"81F0",  -- 239        st   g
        x"01F1",  -- 240        ld   cm84
        x"81F2",  -- 241        st   hr
        x"01F0",  -- 242 row    ld   g
        x"81F3",  -- 243        st   gg
        x"0208",  -- 244        ld   <s7                 ; S7 Both: the ceiling is a floor too
        x"E0FD",  -- 245        jp   ro1
        x"01EF",  -- 246        ld   full
        x"31F0",  -- 247        sub  g
        x"817D",  -- 248        st   t0
        x"31F0",  -- 249        sub  g
        x"E0FD",  -- 250        jp   ro1
        x"017D",  -- 251        ld   t0
        x"81F3",  -- 252        st   gg
        x"01F3",  -- 253 ro1    ld   gg
        x"61CE",  -- 254        mulq d2
        x"31D7",  -- 255        sub  c1304
        x"8180",  -- 256        st   out
        x"5004",  -- 257        shr  2
        x"817D",  -- 258        st   t0
        x"5004",  -- 259        shr  2
        x"117D",  -- 260        add  t0
        x"817D",  -- 261        st   t0
        x"01D4",  -- 262        ld   h0
        x"317D",  -- 263        sub  t0
        x"31F4",  -- 264        sub  c520
        x"D10B",  -- 265        jn   ro4
        x"0175",  -- 266        ld   zero
        x"11F4",  -- 267 ro4    add  c520
        x"8184",  -- 268        st   out+4
        x"01F3",  -- 269        ld   gg
        x"61D1",  -- 270        mulq wall
        x"61CB",  -- 271        mulq c16692
        x"817D",  -- 272        st   t0
        x"01D1",  -- 273        ld   wall
        x"317D",  -- 274        sub  t0
        x"8188",  -- 275        st   out+8
        x"01BF",  -- 276        ld   ph+7
        x"500C",  -- 277        shr  6
        x"1180",  -- 278        add  out
        x"8187",  -- 279        st   out+7
        x"01EF",  -- 280        ld   full
        x"31F3",  -- 281        sub  gg
        x"817D",  -- 282        st   t0
        x"617D",  -- 283        mulq t0
        x"5002",  -- 284        shr  1
        x"11F5",  -- 285        add  c16383
        x"61CD",  -- 286        mulq dxb
        x"8181",  -- 287        st   out+1
        x"4211",  -- 288        mul  <hf
        x"817D",  -- 289        st   t0
        x"117D",  -- 290        add  t0
        x"8182",  -- 291        st   out+2
        x"01F3",  -- 292        ld   gg
        x"61F3",  -- 293        mulq gg
        x"61E0",  -- 294        mulq w16
        x"817D",  -- 295        st   t0
        x"0175",  -- 296        ld   zero
        x"317D",  -- 297        sub  t0
        x"31E1",  -- 298        sub  off
        x"8183",  -- 299        st   out+3
        x"01F3",  -- 300        ld   gg
        x"41F6",  -- 301        mul  c19
        x"817D",  -- 302        st   t0
        x"01F7",  -- 303        ld   c2
        x"317D",  -- 304        sub  t0
        x"8185",  -- 305        st   out+5
        x"01F2",  -- 306        ld   hr
        x"E135",  -- 307        jp   ro2
        x"0175",  -- 308        ld   zero
        x"5008",  -- 309 ro2    shr  4
        x"8186",  -- 310        st   out+6
        x"01F2",  -- 311        ld   hr
        x"1213",  -- 312        add  <hd
        x"81F2",  -- 313        st   hr
        x"01F0",  -- 314        ld   g
        x"3210",  -- 315        sub  <dg
        x"E13E",  -- 316        jp   ro3
        x"0175",  -- 317        ld   zero
        x"81F0",  -- 318 ro3    st   g
        x"020B",  -- 319 wait   ld   <ok
        x"D169",  -- 320        jn   send
        x"01C7",  -- 321        ld   ti
        x"3173",  -- 322        sub  c128
        x"E13F",  -- 323        jp   wait
        x"0176",  -- 324        ld   tp
        x"81F8",  -- 325        st   tv
        x"0209",  -- 326        ld   <s8                 ; S8 Shards: four times as steep, cut off
        x"E151",  -- 327        jp   ta1
        x"0176",  -- 328        ld   tp
        x"1176",  -- 329        add  tp
        x"1176",  -- 330        add  tp
        x"1176",  -- 331        add  tp
        x"31F9",  -- 332        sub  c4096
        x"D14F",  -- 333        jn   ta2
        x"0175",  -- 334        ld   zero
        x"11F9",  -- 335 ta2    add  c4096
        x"81F8",  -- 336        st   tv
        x"01F8",  -- 337 ta1    ld   tv
        x"61CA",  -- 338        mulq amp
        x"81F8",  -- 339        st   tv
        x"41FA",  -- 340        mul  c2032
        x"8284",  -- 341        st   >td
        x"01F8",  -- 342        ld   tv
        x"41FB",  -- 343        mul  c1193
        x"8284",  -- 344        st   >td
        x"01F8",  -- 345        ld   tv
        x"41FC",  -- 346        mul  c695
        x"8284",  -- 347        st   >td
        x"01F8",  -- 348        ld   tv
        x"41FD",  -- 349        mul  c464
        x"8284",  -- 350        st   >td
        x"0176",  -- 351        ld   tp
        x"1178",  -- 352        add  tdd
        x"8176",  -- 353        st   tp
        x"0178",  -- 354        ld   tdd
        x"31F7",  -- 355        sub  c2
        x"8178",  -- 356        st   tdd
        x"01C7",  -- 357        ld   ti
        x"1174",  -- 358        add  one
        x"81C7",  -- 359        st   ti
        x"C13F",  -- 360        jmp  wait
        x"01FE",  -- 361 send   ld   c8
        x"817A",  -- 362 se1    st   xv
        x"8310",  -- 363        st   >x
        x"0D80",  -- 364        ld   out[x]
        x"8304",  -- 365        st   >par
        x"017A",  -- 366        ld   xv
        x"3174",  -- 367        sub  one
        x"E16A",  -- 368        jp   se1
        x"8302",  -- 369        st   >go
        x"C0F2",  -- 370        jmp  row
        x"0080",  -- 371 c128   128
        x"0001",  -- 372 one    1
        x"0000",  -- 373 zero   0
        x"0000",  -- 374 tp     0
        x"007F",  -- 375 c127   127
        x"0000",  -- 376 tdd    0
        x"0007",  -- 377 c7     7
        x"0000",  -- 378 xv     0
        x"0100",  -- 379 c256   256
        x"0000",  -- 380 hue    0
        x"0000",  -- 381 t0     0
        x"7918",  -- 382 c31000 31000
        x"0514",  -- 383 c1300  1300
        x"0000",  -- 384 out    0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 385        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 386        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 387        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 388        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 389        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 390        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 391        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 392        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 393        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 394        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 395        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 396        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 397        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 398        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 399        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 400        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 401        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 402        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 403        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 404        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 405        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 406        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 407        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 408        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 409        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 410        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 411        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 412        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 413        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 414        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 415        0, 0, 0, 0, 0, 0, 0, 0
        x"4F40",  -- 416 h      20288, 17664, 16384, 18016, 0, 32736, 0, 19648
        x"4500",  -- 417        20288, 17664, 16384, 18016, 0, 32736, 0, 19648
        x"4000",  -- 418        20288, 17664, 16384, 18016, 0, 32736, 0, 19648
        x"4660",  -- 419        20288, 17664, 16384, 18016, 0, 32736, 0, 19648
        x"0000",  -- 420        20288, 17664, 16384, 18016, 0, 32736, 0, 19648
        x"7FE0",  -- 421        20288, 17664, 16384, 18016, 0, 32736, 0, 19648
        x"0000",  -- 422        20288, 17664, 16384, 18016, 0, 32736, 0, 19648
        x"4CC0",  -- 423        20288, 17664, 16384, 18016, 0, 32736, 0, 19648
        x"4F40",  -- 424 e      20288, 17664, 16384, 18016, 0, 32736, 0, 19648
        x"4500",  -- 425        20288, 17664, 16384, 18016, 0, 32736, 0, 19648
        x"4000",  -- 426        20288, 17664, 16384, 18016, 0, 32736, 0, 19648
        x"4660",  -- 427        20288, 17664, 16384, 18016, 0, 32736, 0, 19648
        x"0000",  -- 428        20288, 17664, 16384, 18016, 0, 32736, 0, 19648
        x"7FE0",  -- 429        20288, 17664, 16384, 18016, 0, 32736, 0, 19648
        x"0000",  -- 430        20288, 17664, 16384, 18016, 0, 32736, 0, 19648
        x"4CC0",  -- 431        20288, 17664, 16384, 18016, 0, 32736, 0, 19648
        x"FA91",  -- 432 inc    -1391, -24336, -2434, -32767, 624, -904, 1460, -13908
        x"A0F0",  -- 433        -1391, -24336, -2434, -32767, 624, -904, 1460, -13908
        x"F67E",  -- 434        -1391, -24336, -2434, -32767, 624, -904, 1460, -13908
        x"8001",  -- 435        -1391, -24336, -2434, -32767, 624, -904, 1460, -13908
        x"0270",  -- 436        -1391, -24336, -2434, -32767, 624, -904, 1460, -13908
        x"FC78",  -- 437        -1391, -24336, -2434, -32767, 624, -904, 1460, -13908
        x"05B4",  -- 438        -1391, -24336, -2434, -32767, 624, -904, 1460, -13908
        x"C9AC",  -- 439        -1391, -24336, -2434, -32767, 624, -904, 1460, -13908
        x"6800",  -- 440 ph     26624, 16384, 16384, 16384, 0, 10430, 20861, 16384
        x"4000",  -- 441        26624, 16384, 16384, 16384, 0, 10430, 20861, 16384
        x"4000",  -- 442        26624, 16384, 16384, 16384, 0, 10430, 20861, 16384
        x"4000",  -- 443        26624, 16384, 16384, 16384, 0, 10430, 20861, 16384
        x"0000",  -- 444        26624, 16384, 16384, 16384, 0, 10430, 20861, 16384
        x"28BE",  -- 445        26624, 16384, 16384, 16384, 0, 10430, 20861, 16384
        x"517D",  -- 446        26624, 16384, 16384, 16384, 0, 10430, 20861, 16384
        x"4000",  -- 447        26624, 16384, 16384, 16384, 0, 10430, 20861, 16384
        x"1450",  -- 448 pof    5200, -15500, 28000, 600, -19700, 24000
        x"C374",  -- 449        5200, -15500, 28000, 600, -19700, 24000
        x"6D60",  -- 450        5200, -15500, 28000, 600, -19700, 24000
        x"0258",  -- 451        5200, -15500, 28000, 600, -19700, 24000
        x"B30C",  -- 452        5200, -15500, 28000, 600, -19700, 24000
        x"5DC0",  -- 453        5200, -15500, 28000, 600, -19700, 24000
        x"0000",  -- 454 bank   0
        x"0000",  -- 455 ti     0
        x"5C28",  -- 456 c23592 23592
        x"23D7",  -- 457 c9175  9175
        x"4E20",  -- 458 amp    20000
        x"4134",  -- 459 c16692 16692
        x"5BB0",  -- 460 c23472 23472
        x"0000",  -- 461 dxb    0
        x"0000",  -- 462 d2     0
        x"2000",  -- 463 c8192  8192
        x"2DD8",  -- 464 c11736 11736
        x"0000",  -- 465 wall   0
        x"0125",  -- 466 c293   293
        x"0041",  -- 467 c65    65
        x"0000",  -- 468 h0     0
        x"599A",  -- 469 c22938 22938
        x"0960",  -- 470 c2400  2400
        x"0518",  -- 471 c1304  1304
        x"000A",  -- 472 c10    10
        x"000E",  -- 473 c14    14
        x"FFE8",  -- 474 cgv    -24
        x"0066",  -- 475 c102   102
        x"FE80",  -- 476 cg2    -384
        x"FBA9",  -- 477 cg4    -1111
        x"0014",  -- 478 c20    20
        x"4000",  -- 479 c16384 16384
        x"0000",  -- 480 w16    0
        x"0000",  -- 481 off    0
        x"2333",  -- 482 c9011  9011
        x"6D60",  -- 483 lvh    28000
        x"07D0",  -- 484 lvl    2000
        x"15E0",  -- 485 c5600  5600
        x"0000",  -- 486 rng    0
        x"1388",  -- 487 g16    5000
        x"0708",  -- 488 c1800  1800
        x"799A",  -- 489 c31130 31130
        x"0666",  -- 490 c1638  1638
        x"0005",  -- 491 c5     5
        x"07D0",  -- 492 c2000  2000
        x"001B",  -- 493 c27    27
        x"001F",  -- 494 c31    31
        x"7FFF",  -- 495 full   32767
        x"0000",  -- 496 g      0
        x"FFAC",  -- 497 cm84   -84
        x"0000",  -- 498 hr     0
        x"0000",  -- 499 gg     0
        x"0208",  -- 500 c520   520
        x"3FFF",  -- 501 c16383 16383
        x"0013",  -- 502 c19    19
        x"0002",  -- 503 c2     2
        x"0000",  -- 504 tv     0
        x"1000",  -- 505 c4096  4096
        x"07F0",  -- 506 c2032  2032
        x"04A9",  -- 507 c1193  1193
        x"02B7",  -- 508 c695   695
        x"01D0",  -- 509 c464   464
        x"0008",  -- 510 c8     8
        others => x"0000"
        -- >>>
    );

    signal s_lvq, s_lcq, s_caq, s_pmq, s_rcq, s_pfq : std_logic_vector(15 downto 0) := (others => '0');
    signal s_htq, s_l0q, s_l1q, s_l2q, s_gq, s_t0q, s_t1q, s_t2q : std_logic_vector(7 downto 0) := (others => '0');
    signal s_aq, s_bq, s_cq, s_dq, s_eq, s_fq : std_logic_vector(7 downto 0) := (others => '0');
    signal s_huq : std_logic_vector(3 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_wa : signal is true;
    attribute no_rw_check of r_wg : signal is true;
    attribute no_rw_check of r_wb : signal is true;
    attribute no_rw_check of r_wc : signal is true;
    attribute no_rw_check of r_wd : signal is true;
    attribute no_rw_check of r_we : signal is true;
    attribute no_rw_check of r_wf : signal is true;
    attribute no_rw_check of r_l0 : signal is true;
    attribute no_rw_check of r_l1 : signal is true;
    attribute no_rw_check of r_l2 : signal is true;
    attribute no_rw_check of r_hu : signal is true;
    attribute no_rw_check of r_ht : signal is true;
    attribute no_rw_check of r_lv : signal is true;
    attribute no_rw_check of r_lc : signal is true;
    attribute no_rw_check of r_ca : signal is true;
    attribute no_rw_check of r_pm : signal is true;

    -- timing class
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_vc   : std_logic_vector(1 downto 0) := "00";            -- lines a frame: 1080 / 720 / 576 / 480
    signal s_one  : std_logic := '0';                                -- few lines a field (480i, 576i)
    signal s_slow : std_logic := '0';                                -- 24 .. 30 fields a second (else 50 / 60)
    signal s_hs   : unsigned(3 downto 0) := "0100";                  -- 1/128 heat cells a pixel
    signal k_dl   : unsigned(5 downto 0) := to_unsigned(8, 6);       -- 1/256 rows of heat cells a line
    signal s_wm1  : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_lc   : unsigned(5 downto 0) := to_unsigned(59, 6);      -- the last heat column
    signal s_cl   : unsigned(8 downto 0) := to_unsigned(480, 9);     -- the last column of fire
    signal s_dg   : unsigned(9 downto 0) := to_unsigned(121, 10);    -- 32768 / rows of fire
    signal s_cx   : std_logic_vector(15 downto 0) := (others => '0');
    signal s_hf   : std_logic_vector(7 downto 0) := x"88";             -- half the columns x -128, its upper byte

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_go   : std_logic;
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt  : unsigned(10 downto 0) := (others => '0');

    -- input
    signal s1_y, s2_y, s3_y, s4_y : unsigned(9 downto 0) := (others => '0');
    signal s1_u, s2_u, s1_v, s2_v : unsigned(9 downto 2) := (others => '0');
    signal s3_u, s3_v : std_logic_vector(7 downto 0) := (others => '0');   -- colour, signed
    signal s1_hs, s1_vs, s1_fn, s2_hs, s2_vs, s2_fn : std_logic := '0';
    signal s5_y   : unsigned(9 downto 0) := (others => '0');
    signal s6_y   : unsigned(7 downto 0) := (others => '0');
    signal s_av   : std_logic_vector(6 downto 5) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';                                -- field start (no avid for 1024 clocks)
    signal s_x    : unsigned(10 downto 0) := (others => '0');        -- the pixel at t5
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0'); -- S7 .. S11
    signal p_av   : std_logic_vector(C_LAT - 1 downto C_P - 1) := (others => '0');
    signal p_hs, p_vs : std_logic_vector(C_LAT - 1 downto C_P - 4) := (others => '1');
    signal s_par  : std_logic := '0';                                -- odd pixel, as it goes into the ring

    -- lines and rows of fire
    signal d_v    : unsigned(1 downto 0) := "00";                    -- the line of its row of cells
    signal d_a, d_b, w_nx, w_s : unsigned(1 downto 0) := "00";       -- places in the row store: above, below, the next one to make, the one being made
    signal d_n    : unsigned(1 downto 0) := "00";                    -- rows begun and not yet passed by the beam

    -- heat rows
    signal k_cv, k_le, k_sm : std_logic := '0';
    signal k_d    : unsigned(13 downto 0) := (others => '0');
    signal k_th   : unsigned(7 downto 0) := to_unsigned(32, 8);
    signal k_n    : unsigned(3 downto 0) := (others => '0');
    signal k_cr   : unsigned(5 downto 0) := (others => '0');
    signal h_x    : unsigned(12 downto 0) := (others => '0');
    signal h_o    : std_logic := '0';
    signal h_tk   : std_logic_vector(2 downto 1) := (others => '0');
    signal h_fl   : std_logic_vector(2 downto 1) := (others => '0');
    signal h_g, h_gw, s_caa, s_cwa : unsigned(5 downto 0) := (others => '0');
    signal h_a    : unsigned(10 downto 0) := (others => '0');
    signal h_sy   : unsigned(13 downto 0) := (others => '0');
    signal h_q, s_cwd : unsigned(14 downto 0) := (others => '0');
    signal s_cwe  : std_logic := '0';
    signal u_rq, u_on, u_v : std_logic := '0';
    signal u_c    : signed(6 downto 0) := (others => '0');           -- the heat column, from -1
    signal u_av   : unsigned(9 downto 0) := (others => '0');
    signal u_th   : signed(10 downto 0) := (others => '0');
    signal u_sm, u_sa : unsigned(16 downto 0) := (others => '0');
    signal u_sq   : unsigned(6 downto 0) := (others => '0');
    signal u_se, u_bl, u_tg, u_ol : unsigned(7 downto 0) := (others => '0');
    signal u_w0, u_w1, u_w2 : unsigned(7 downto 0) := (others => '0');
    signal u_ac   : unsigned(9 downto 0) := (others => '0');
    signal u_df   : signed(8 downto 0) := (others => '0');
    signal u_dq   : signed(7 downto 0) := (others => '0');
    signal u_nw   : std_logic_vector(7 downto 0) := (others => '0');
    signal u_we   : std_logic := '0';
    signal u_mx, p_hi : unsigned(9 downto 0) := (others => '0');
    signal u_mn, p_lo : unsigned(9 downto 0) := (others => '1');
    signal s_hta  : unsigned(10 downto 0) := (others => '0');
    signal s_hwa  : unsigned(10 downto 0) := (others => '0');
    signal h_r    : unsigned(7 downto 0) := (others => '0');         -- the map's word in a register

    -- the waves' tables being written
    signal w_i    : unsigned(6 downto 0) := (others => '0');
    signal w_k    : unsigned(1 downto 0) := "00";
    signal w_bk   : std_logic := '0';
    signal w_ng   : std_logic := '0';
    signal w_wa   : unsigned(8 downto 0) := (others => '0');
    signal w_wd   : signed(7 downto 0) := (others => '0');
    signal w_v    : signed(7 downto 0) := (others => '0');
    signal w_we   : std_logic_vector(3 downto 0) := "0000";
    signal w_go   : std_logic := '0';

    -- a row's numbers: handed over by the processor (n_) and in use (a_)
    signal n_f    : std_logic := '0';                                -- a row is waiting
    signal n_yr, a_yr : signed(13 downto 0) := (others => '0');      -- 0  its height
    signal n_dx, a_dx : unsigned(13 downto 0) := (others => '0');    -- 1  from column to column, 1/256
    signal n_xs   : signed(14 downto 0) := (others => '0');          -- 2  the first column
    signal n_xo, a_xo : signed(13 downto 0) := (others => '0');      -- 3  the lean
    signal n_h0, a_h0 : signed(12 downto 0) := (others => '0');      -- 4  the flame's width there
    signal n_tp, a_tp : signed(4 downto 0) := (others => '0');       -- 5  added to the light: flames are darker at the top
    signal n_hr, a_hr : unsigned(9 downto 0) := (others => '0');     -- 6  the heat row, 6.4
    signal n_yp, a_yp : unsigned(7 downto 0) := (others => '0');     -- 7  the first wave's place there
    signal n_w, a_w : unsigned(12 downto 0) := (others => '0');      -- 8  the burner's half width

    -- the ray's clock
    signal t      : std_logic_vector(0 to 16) := (others => '0');
    signal m_on   : std_logic := '0';
    signal m_st   : std_logic;
    signal m_wc   : signed(9 downto 0) := (others => '0');           -- the column that is written now

    -- once a ray
    signal x_r    : signed(22 downto 0) := (others => '0');
    signal x_l    : signed(14 downto 0) := (others => '0');
    signal x_gb, x_ga, x_gp : unsigned(7 downto 0) := (others => '0');
    signal x_gq   : signed(7 downto 0) := (others => '0');
    signal x_aa   : signed(8 downto 0) := (others => '0');
    signal x_hh   : signed(9 downto 0) := (others => '0');
    signal x_0w, x_0 : signed(14 downto 0) := (others => '0');
    signal x_zw   : signed(11 downto 0) := (others => '0');
    signal x_z1, x_zc, x_e1, x_er, x_f1, x_fr, y_b1, y_br, y_d1, y_dr : unsigned(7 downto 0) := (others => '0');
    signal q_x    : signed(10 downto 0) := (others => '0');          -- the heat column, 7.4
    signal q_dx   : unsigned(2 downto 0) := "010";
    signal q_c1   : unsigned(5 downto 0) := (others => '0');
    signal q_ad, q_fs : std_logic := '0';
    signal q_a, q_b, q_vl, q_vr : unsigned(7 downto 0) := (others => '0');
    signal q_f    : unsigned(3 downto 0) := (others => '0');
    signal q_ac   : unsigned(9 downto 0) := (others => '0');
    signal q_rb   : unsigned(5 downto 0) := (others => '0');
    signal q_hv   : signed(10 downto 0) := (others => '0');
    signal q_mx   : signed(12 downto 0) := (others => '0');
    signal q_hw, q_h1, q_h2 : signed(13 downto 0) := (others => '0');

    -- the places along the ray
    type t_sl is array (natural range <>) of signed(6 downto 0);
    signal m1_a, m1_c, m4_b, m5_s, m6_d, m7_b, m8_e, m10_x, m11_f : unsigned(7 downto 0) := (others => '0');
    signal m3_a, m3_c, m6_b, m7_b1, m8_b, m8_d, m10_e, m11_e, m12_e, m13_e, m13_f : signed(7 downto 0) := (others => '0');
    signal m4_s, m9_s, m14_s : signed(8 downto 0) := (others => '0');
    signal m_sl   : t_sl(5 to 18) := (others => (others => '0'));
    signal m10_2  : signed(14 downto 0) := (others => '0');
    signal m11_w  : signed(15 downto 0) := (others => '0');
    signal m12_x, m13_x, m14_x, m15_x, m16_x, m16_z, m17_g, m17_k, m18_g : unsigned(9 downto 0) := (others => '0');
    signal m14_z  : signed(11 downto 0) := (others => '0');
    signal m15_z  : signed(12 downto 0) := (others => '0');
    signal m18_k  : unsigned(8 downto 0) := (others => '0');
    signal m19_l  : unsigned(10 downto 0) := (others => '0');
    signal m19_h, m20_f : signed(13 downto 0) := (others => '0');
    signal m21_f, m22_f, m23_f, m24_f : signed(8 downto 0) := (others => '0');
    signal m23_p, m24_p : signed(11 downto 0) := (others => '0');
    signal m23_c, m24_c, m25_c : unsigned(3 downto 0) := (others => '0');
    signal m24_d  : signed(12 downto 0) := (others => '0');
    signal m24_n  : signed(9 downto 0) := (others => '0');
    signal m25_d, m26_d, m27_d : unsigned(11 downto 0) := (others => '0');
    signal m25_n  : unsigned(7 downto 0) := (others => '0');
    signal m25_0  : std_logic := '0';
    signal m27_m  : unsigned(5 downto 0) := (others => '0');
    signal m27_s, m28_s, m29_s : unsigned(2 downto 0) := (others => '0');
    signal m28_a, m28_b : unsigned(14 downto 0) := (others => '0');
    signal m29_p  : unsigned(17 downto 0) := (others => '0');
    signal m30_g  : unsigned(11 downto 0) := (others => '0');
    signal m31_a, m31_n : unsigned(15 downto 0) := (others => '0');

    -- logarithm and share
    signal l_s, l_d : unsigned(15 downto 0) := (others => '0');
    signal l_e    : unsigned(3 downto 0) := (others => '0');
    signal l_n, z_n : std_logic := '0';
    signal l_x    : signed(16 downto 0) := (others => '0');
    signal z_s, z_d, z_l : unsigned(7 downto 0) := (others => '0');
    signal z_q    : unsigned(2 downto 0) := (others => '0');
    signal z_we   : std_logic_vector(3 downto 0) := "0000";
    signal z_wa   : unsigned(8 downto 0) := (others => '0');
    signal z_wd   : std_logic_vector(7 downto 0) := (others => '0');
    signal z_wh   : std_logic_vector(3 downto 0) := (others => '0');

    -- the surface
    signal r_la   : unsigned(8 downto 0) := (others => '0');
    signal r_ha   : unsigned(9 downto 0) := (others => '0');
    signal r_hp   : std_logic_vector(2 downto 1) := "00";
    signal i_a, i_b : unsigned(7 downto 0) := (others => '0');
    signal i_m    : unsigned(8 downto 0) := (others => '0');
    signal i_a1, i_b1 : unsigned(7 downto 0) := (others => '0');
    signal i_v, i_n, i_c : unsigned(9 downto 0) := (others => '0');
    signal i_d    : signed(10 downto 0) := (others => '0');
    signal fl     : signed(12 downto 0) := (others => '0');          -- the light, 16 an octave, and 1/16 of that
    signal j_a, j_b : unsigned(3 downto 0) := (others => '0');
    signal j_m    : unsigned(4 downto 0) := (others => '0');
    signal j_v, j_n, j_c : unsigned(5 downto 0) := (others => '0');
    signal j_d    : signed(6 downto 0) := (others => '0');
    signal wf     : signed(9 downto 0) := (others => '0');           -- the back half's share, 512 = all

    -- a pixel
    type t_c10 is array (0 to 2) of signed(9 downto 0);
    type t_c13 is array (0 to 2) of signed(12 downto 0);
    type t_c9  is array (0 to 2) of signed(8 downto 0);
    type t_c15 is array (0 to 2) of signed(14 downto 0);
    type t_i9  is array (0 to 2) of unsigned(8 downto 0);
    type t_b8  is array (0 to 2) of unsigned(7 downto 0);
    signal l_y, s_l, l2_l : unsigned(9 downto 0) := (others => '0');
    signal c0_c   : signed(8 downto 0) := (others => '0');
    signal c1_c   : signed(12 downto 0) := (others => '0');
    signal f1_g, f2_g : signed(12 downto 0) := (others => '0');
    signal f1_w   : t_c15 := (others => (others => '0'));
    signal f2_e   : t_c10 := (others => (others => '0'));
    signal f3_i   : t_c13 := (others => (others => '0'));
    signal f4_i   : t_i9 := (others => (others => '0'));
    signal f6_c   : t_b8 := (others => (others => '0'));
    signal f7_r   : unsigned(10 downto 0) := (others => '0');
    signal f7_g   : unsigned(11 downto 0) := (others => '0');
    signal f7_a, f7_b, f8_a, f8_b, f9_a, f9_b : unsigned(7 downto 0) := (others => '0');
    signal f8_s   : unsigned(12 downto 0) := (others => '0');
    signal f9_y, f10_y, f11_y : unsigned(9 downto 0) := (others => '0');
    signal f10_d  : signed(8 downto 0) := (others => '0');
    signal f11_c  : signed(9 downto 0) := (others => '0');
    signal f12_y  : unsigned(10 downto 0) := (others => '0');
    signal f12_c  : signed(10 downto 0) := (others => '0');
    signal f13_y  : unsigned(9 downto 0) := (others => '0');
    signal f13_c  : signed(9 downto 0) := (others => '0');
    signal g1_g   : unsigned(4 downto 0) := (others => '0');
    signal g2_g, g3_g : unsigned(4 downto 0) := (others => '0');
    type t_g5 is array (natural range <>) of unsigned(4 downto 0);
    signal g_g    : t_g5(4 to 10) := (others => (others => '0'));
    signal b_y    : unsigned(7 downto 0) := (others => '0');
    signal b_c, b1_c, b2_c, b3_c : std_logic_vector(7 downto 0) := (others => '0');
    signal b_yp   : signed(13 downto 0) := (others => '0');
    signal b_cp   : signed(12 downto 0) := (others => '0');
    signal f_od, f1_od, f2_od, f3_od : std_logic := '0';

    -- the processor
    signal c_on   : std_logic := '0';
    signal c_ph   : unsigned(1 downto 0) := "00";
    signal c_pc   : unsigned(C_PMA - 1 downto 0) := (others => '0');
    signal c_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal c_ad, c_ra : unsigned(C_PMA - 1 downto 0);
    signal c_xr   : std_logic_vector(4 downto 0) := (others => '0');
    signal c_in, c_m : std_logic_vector(15 downto 0) := (others => '0');
    signal c_a    : signed(16 downto 0) := (others => '0');
    signal c_qq   : unsigned(15 downto 0) := (others => '0');
    signal c_cnt  : unsigned(5 downto 0) := (others => '0');
    signal c_we, c_ow, c_ex, c_mu : std_logic := '0';
    signal c_ng   : std_logic;
    signal w_x, w_par, w_rgo, w_td, w_tb : std_logic;
    -- a field's numbers
    signal p_gn   : signed(11 downto 0) := (others => '0');          -- 9  gain
    signal p_kc   : unsigned(3 downto 0) := (others => '0');         -- 10 the camera's light in the fire
    signal p_g0   : unsigned(3 downto 0) := (others => '0');         -- 11 the scene behind it (64 = 1)
    signal p_thr  : unsigned(9 downto 0) := (others => '1');         -- 12 brighter than this burns
    signal p_gq   : unsigned(6 downto 0) := (others => '0');         -- 13 how steeply (16 = 1)
    signal p_cap  : unsigned(7 downto 0) := (others => '0');         -- 14 at most this hot
    signal p_ls   : unsigned(4 downto 0) := (others => '0');         -- 15 what a row costs
    signal p_en, p_ew : t_c9 := (others => (others => '0'));         -- 16 .. 18 exposure of the front half (32 an octave), 19 .. 21 what the back half has more
    signal p_wd   : std_logic_vector(1 downto 0) := "01";            -- 22 where the heat leans
    type t_ph is array (0 to 6) of unsigned(7 downto 0);
    signal p_ph   : t_ph := (others => (others => '0'));             -- 24 .. 30 where the waves are

    -- output
    signal s_ey   : unsigned(9 downto 0) := (others => '0');         -- light, 0 .. 1023
    signal s_eu, s_ev : signed(9 downto 0) := (others => '0');       -- colour, Cb and Cr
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
                when 0 | 4      => s_vc <= "11"; s_hs <= "1000"; s_wm1 <= to_unsigned(719, 11);     -- 480
                when 8 | 12     => s_vc <= "10"; s_hs <= "1000"; s_wm1 <= to_unsigned(719, 11);     -- 576
                when 5 | 6 | 14 => s_vc <= "01"; s_hs <= "0110"; s_wm1 <= to_unsigned(1279, 11);    -- 720p
                when others     => s_vc <= "00"; s_hs <= "0100"; s_wm1 <= to_unsigned(1919, 11);    -- 1080
            end case;
            case to_integer(unsigned(s_tid)) is
                when 11 | 3 | 9 | 7 | 13 | 15 => s_slow <= '1';                -- 24 .. 30 fields a second
                when others                   => s_slow <= '0';
            end case;
            case to_integer(unsigned(s_tid)) is                                -- 256 / the lines of a row of heat cells; 32768 / rows of fire
                when 0          => k_dl <= to_unsigned(36, 6); s_dg <= to_unsigned(546, 10);
                when 4          => k_dl <= to_unsigned(18, 6); s_dg <= to_unsigned(273, 10);
                when 8          => k_dl <= to_unsigned(30, 6); s_dg <= to_unsigned(455, 10);
                when 12         => k_dl <= to_unsigned(15, 6); s_dg <= to_unsigned(228, 10);
                when 5 | 6 | 14 => k_dl <= to_unsigned(12, 6); s_dg <= to_unsigned(182, 10);
                when 1 | 2 | 10 => k_dl <= to_unsigned(16, 6); s_dg <= to_unsigned(243, 10);
                when others     => k_dl <= to_unsigned(8, 6);  s_dg <= to_unsigned(121, 10);
            end case;
            s_one <= '0';
            if s_tid(2 downto 0) = "000" then                                  -- 480i, 576i: every second sample line
                s_one <= '1';
            end if;
            q_dx <= s_hs(3 downto 1);                                          -- heat cells from column to column, in sixteenths
            case s_vc is
                when "00"   => s_lc <= to_unsigned(59, 6); s_cl <= to_unsigned(480, 9); s_cx <= std_logic_vector(to_unsigned(12427, 16)); s_hf <= x"88";
                when "01"   => s_lc <= to_unsigned(59, 6); s_cl <= to_unsigned(320, 9); s_cx <= std_logic_vector(to_unsigned(18641, 16)); s_hf <= x"B0";
                when others => s_lc <= to_unsigned(44, 6); s_cl <= to_unsigned(180, 9); s_cx <= std_logic_vector(to_unsigned(24855, 16)); s_hf <= x"D3";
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
            s1_u  <= unsigned(data_in.v(9 downto 2));  -- the hardware carries Cr on u and Cb on v
            s1_v  <= unsigned(data_in.u(9 downto 2));
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            s2_y  <= s1_y;  s2_u <= s1_u;  s2_v <= s1_v;
            s2_hs <= s1_hs; s2_vs <= s1_vs; s2_fn <= s1_fn;
            s3_y  <= s2_y;
            s4_y  <= s3_y;
            s5_y  <= s4_y;
            s3_u  <= (not s2_u(9)) & std_logic_vector(s2_u(8 downto 2));
            s3_v  <= (not s2_v(9)) & std_logic_vector(s2_v(8 downto 2));
            s6_y  <= (s5_y(9 downto 6) - 1) & s5_y(5 downto 2);            -- black = 0
            if s5_y(9 downto 6) = 0 then
                s6_y <= (others => '0');
            end if;
            s_av  <= s_av(5) & g_avid;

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
                s_x <= s_x + 1;
            end if;
            s_wp <= s_wp + 1;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The rings. r_lv: written with light and avid at t5, syncs at t2; read so that light and avid are at C_P - 1 in s_lvq. r_lc: light at t6 and colour at
    -- t3 (Cb of the even pixels, Cr of the odd ones); read so that light is at C_E - 5 and colour at C_E - 8 in s_lcq.
    ---------------------------------------------------------------------------
    p_rlv : process(clk)
        variable v_x : std_logic;
        variable v_c : std_logic_vector(7 downto 0);
    begin
        if rising_edge(clk) then
            v_x   := not s_par and not g_go;
            s_par <= v_x;
            if v_x = '0' then v_c := s3_u; else v_c := s3_v; end if;
            r_lv(to_integer(s_wp)) <= "000" & std_logic_vector(s5_y) & s_av(5) & s2_vs & s2_hs;
            s_lvq <= r_lv(to_integer(s_wp - (C_P - 7)));
            r_lc(to_integer(s_wp)) <= std_logic_vector(s6_y) & v_c;
            s_lcq <= r_lc(to_integer(s_wp - (C_E - 12)));
        end if;
    end process;

    -- syncs and avid go on through flip-flops
    p_syn : process(clk)
    begin
        if rising_edge(clk) then
            p_hs(C_LAT - 1 downto C_P - 3) <= p_hs(C_LAT - 2 downto C_P - 4);
            p_vs(C_LAT - 1 downto C_P - 3) <= p_vs(C_LAT - 2 downto C_P - 4);
            p_av(C_LAT - 1 downto C_P) <= p_av(C_LAT - 2 downto C_P - 1);
        end if;
    end process;
    p_hs(C_P - 4) <= s_lvq(0);
    p_vs(C_P - 4) <= s_lvq(1);
    p_av(C_P - 1) <= s_lvq(2);

    ---------------------------------------------------------------------------
    -- Rows of heat cells: k_d = the line's place in them, row (6 bits) and 1/256. A row is taken in from the lines that cross 32, 56, 80 .. (s_one:
    -- 32, 80 ..), so its last quarter is free: there the finished row is worked out (k_cv, k_cr). k_le = the end of a line, after its cells.
    ---------------------------------------------------------------------------
    p_row : process(clk)
        variable v_d : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            k_cv <= '0';
            k_le <= p_av(C_P + 9) and not p_av(C_P + 8);
            v_d  := k_d + k_dl;
            if s_fld = '1' then
                k_d  <= resize(k_dl, 14) + 32;
                k_th <= to_unsigned(32, 8);
                k_n  <= (others => '0');
            elsif k_le = '1' then
                k_d <= v_d;
                if v_d(8) /= k_d(8) then
                    k_th <= to_unsigned(32, 8);
                    k_n  <= (others => '0');
                elsif k_sm = '1' then
                    k_n <= k_n + 1;
                    if s_one = '1' then
                        k_th <= k_th + 48;
                    else
                        k_th <= k_th + 24;
                    end if;
                end if;
                if k_sm = '1' and k_n(1 downto 0) = 3 and (k_n(2) or s_one) = '1' then
                    k_cv <= '1';
                    k_cr <= k_d(13 downto 8);
                end if;
            end if;
            k_sm <= '0';
            if k_d(7 downto 0) >= k_th and k_n(3) = '0' and (k_n(2) and s_one) = '0' then
                k_sm <= '1';
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Heat cells coming in. h_x = the pixel's place in them, column (6 bits) and 1/128, at C_P + 1. Pairs of pixels, 8 of them a cell and line. r_ca holds
    -- the running sums by column; the word of the cell being summed waits in h_q.
    ---------------------------------------------------------------------------
    p_sum : process(clk)
        variable v_s, v_n : std_logic;
    begin
        if rising_edge(clk) then
            -- C_P + 1
            if p_av(C_P + 1) = '0' or p_av(C_P) = '0' then
                h_x <= resize(s_hs(3 downto 1), 13);
                h_o <= '0';
            else
                h_x <= h_x + s_hs;
                h_o <= not h_o;
            end if;
            -- a pair's first pixel decides whether it is taken, and whether the cell before is complete
            case s_vc is
                when "00"   => v_s := not h_x(3);
                when "01"   => v_s := not (h_x(3) and h_x(2));
                when others => v_s := '1';
            end case;
            h_tk <= h_tk(1) & (v_s and k_sm and p_av(C_P + 1) and not h_o);
            v_n  := '0';
            if p_av(C_P + 2) = '1' and k_sm = '1' and h_o = '0' and (p_av(C_P + 1) = '0' or h_x(7) /= h_g(0)) then
                v_n := '1';
            end if;
            h_fl <= h_fl(1) & v_n;
            if h_o = '0' and p_av(C_P + 1) = '1' then
                h_g <= h_x(12 downto 7);
            end if;
            if v_n = '1' then
                h_gw <= h_g;
            end if;

            -- two pixels, then the cell's pairs
            h_a <= resize(s_l, 11) + resize(l2_l, 11);
            if h_fl(1) = '1' then
                h_sy <= (others => '0');
            elsif h_tk(2) = '1' then
                h_sy <= h_sy + h_a;
            end if;

            -- into the running sums
            if u_on = '1' then
                s_caa <= unsigned(u_c(5 downto 0));
            else
                s_caa <= h_g;
            end if;
            if k_n = 0 then
                h_q <= (others => '0');
            else
                h_q <= unsigned(s_caq(14 downto 0));
            end if;
            s_cwd <= h_q + h_sy(13 downto 2);
            s_cwe <= h_fl(1);
            s_cwa <= h_gw;
        end if;
    end process;

    p_rca : process(clk)
    begin
        if rising_edge(clk) then
            if s_cwe = '1' then
                r_ca(to_integer(s_cwa)) <= '0' & std_logic_vector(s_cwd);
            end if;
            s_caq <= r_ca(to_integer(s_caa));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The heat. A finished row of the picture: every cell takes the hotter one of its own light above the floor (u_se) and what the three cells below it held
    -- less the loss (u_bl), and goes a quarter of the way there. One cell in the 17 clocks of a ray; the map's one read port serves both (p_hta).
    ---------------------------------------------------------------------------
    p_heat : process(clk)
        variable v_t : signed(10 downto 0);
        variable v_x : unsigned(7 downto 0);
        variable v_a : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            if k_cv = '1' then
                u_rq <= '1';
            end if;
            if t(16) = '1' then
                u_v   <= u_on and not u_c(6);
                s_hwa <= f_la(k_cr, unsigned(u_c(5 downto 0)));
                if u_on = '0' then
                    if u_rq = '1' then
                        u_on <= '1';
                        u_rq <= '0';
                    end if;
                    u_c <= to_signed(-1, 7);
                else
                    u_c <= u_c + 1;
                    if u_c(5 downto 0) = signed(s_lc) then
                        u_on <= '0';
                    end if;
                end if;
            end if;

            -- its own light: the mean, how far above the floor, times the steepness
            if s_one = '1' then
                u_av <= unsigned(s_caq(13 downto 4));
            else
                u_av <= unsigned(s_caq(14 downto 5));
            end if;
            u_th <= f_s(u_av) - f_s(p_thr);
            if t(6) = '1' then
                u_sm <= (others => '0');
                u_sq <= p_gq;
                u_sa <= resize(unsigned(u_th(9 downto 0)), 17);
                if u_th(10) = '1' then
                    u_sa <= (others => '0');
                end if;
            else
                if u_sq(0) = '1' then
                    u_sm <= u_sm + u_sa;
                end if;
                u_sq <= '0' & u_sq(6 downto 1);
                u_sa <= u_sa(15 downto 0) & '0';
            end if;
            if t(14) = '1' then
                u_se <= u_sm(11 downto 4);
                if u_sm(16 downto 12) /= 0 or u_sm(11 downto 4) > p_cap then
                    u_se <= p_cap;
                end if;
            end if;

            -- from below
            if t(5) = '1' then
                u_w0 <= u_w1;
                u_w1 <= u_w2;
                u_w2 <= h_r;
                if k_cr = 33 or u_c(5 downto 0) = signed(s_lc) then
                    u_w2 <= (others => '0');
                end if;
            elsif u_on = '0' then
                u_w1 <= (others => '0');
                u_w2 <= (others => '0');
            end if;
            if (t(6) = '1' and p_wd = "00") or (t(6) = '0' and p_wd /= "11") then
                v_x := u_w2;
            else
                v_x := u_w0;
            end if;
            if t(6) = '1' then
                v_a := '0' & u_w1 & '0';
            else
                v_a := u_ac;
            end if;
            if t(6) = '1' or t(7) = '1' then
                u_ac <= v_a + v_x;
            end if;
            if t(6) = '1' then
                u_ol <= h_r;
            end if;
            v_t := f_s(u_ac) - f_s(p_ls & "00");
            if t(8) = '1' then
                u_bl <= unsigned(v_t(9 downto 2));
                if v_t(10) = '1' then
                    u_bl <= (others => '0');
                end if;
            end if;

            -- the hotter one, a quarter of the way
            if t(15) = '1' then
                u_tg <= u_bl;
                if u_se > u_bl then
                    u_tg <= u_se;
                end if;
            end if;
            if t(16) = '1' then
                u_df <= f_s(u_tg) - f_s(u_ol);
            end if;
            if t(0) = '1' then
                v_t  := resize(u_df, 11) + 3;
                u_dq <= v_t(9 downto 2);
            end if;
            if t(1) = '1' then
                u_nw <= std_logic_vector(u_ol + unsigned(u_dq));
            end if;
            u_we <= t(6) and u_v;

            -- the brightest and the darkest cell of a field
            if t(5) = '1' and u_on = '1' and u_c(6) = '0' then
                if u_av > u_mx then u_mx <= u_av; end if;
                if u_av < u_mn then u_mn <= u_av; end if;
            end if;
            if s_fld = '1' then
                p_hi <= u_mx;
                p_lo <= u_mn;
                u_mx <= (others => '0');
                u_mn <= (others => '1');
            end if;
        end if;
    end process;

    -- the map's read port: for the ray at clocks 0, 1; for the row that burns at 2, 3 (its word is in h_r three clocks later); it is written at clock 7
    p_hta : process(clk)
        variable v_r, v_c : unsigned(5 downto 0);
    begin
        if rising_edge(clk) then
            if t(0) = '1' then
                v_r := a_hr(9 downto 4);
            elsif t(1) = '1' then
                v_r := q_rb;
            elsif t(2) = '1' then
                v_r := k_cr + 1;
            else
                v_r := k_cr;
            end if;
            if t(0) = '1' or t(1) = '1' then
                v_c := q_c1;
            elsif t(2) = '1' then
                v_c := unsigned(u_c(5 downto 0)) + 1;
            else
                v_c := unsigned(u_c(5 downto 0));
            end if;
            s_hta <= f_la(v_r, v_c);
            h_r   <= unsigned(s_htq);
        end if;
    end process;

    p_rht : process(clk)
    begin
        if rising_edge(clk) then
            if u_we = '1' then
                r_ht(to_integer(s_hwa)) <= u_nw;
            end if;
            s_htq <= r_ht(to_integer(s_hta));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The waves' tables: half a wave comes from the processor, one place of the four tables after the other; the other half is the same upside down
    ---------------------------------------------------------------------------
    p_wvw : process(clk)
    begin
        if rising_edge(clk) then
            w_go <= w_td;
            w_ng <= w_go;
            if w_td = '1' then
                w_v <= c_a(7 downto 0);
            end if;
            if w_go = '1' then
                w_wa <= (not w_bk) & '0' & w_i;
                w_wd <= w_v;
            else
                w_wa(7) <= '1';
                w_wd <= -w_v;
            end if;
            w_we <= "0000";
            if w_go = '1' or w_ng = '1' then
                w_we(to_integer(w_k)) <= '1';
            end if;
            if w_tb = '1' then
                w_bk <= c_a(0);
                w_i  <= (others => '0');
                w_k  <= "00";
            elsif w_ng = '1' then
                w_k <= w_k + 1;
                if w_k = 3 then
                    w_i <= w_i + 1;
                end if;
            end if;
        end if;
    end process;

    p_wva : process(clk)
    begin
        if rising_edge(clk) then
            if w_we(0) = '1' then
                r_wa(to_integer(w_wa)) <= std_logic_vector(w_wd);
            end if;
            s_aq <= r_wa(to_integer(w_bk & m1_a));
        end if;
    end process;
    p_wvg : process(clk)
    begin
        if rising_edge(clk) then
            if w_we(0) = '1' then
                r_wg(to_integer(w_wa)) <= std_logic_vector(w_wd);
            end if;
            s_gq <= r_wg(to_integer(w_bk & x_ga));
        end if;
    end process;
    p_wvb : process(clk)
    begin
        if rising_edge(clk) then
            if w_we(1) = '1' then
                r_wb(to_integer(w_wa)) <= std_logic_vector(w_wd);
            end if;
            s_bq <= r_wb(to_integer(w_bk & m4_b));
        end if;
    end process;
    p_wvc : process(clk)
    begin
        if rising_edge(clk) then
            if w_we(1) = '1' then
                r_wc(to_integer(w_wa)) <= std_logic_vector(w_wd);
            end if;
            s_cq <= r_wc(to_integer(w_bk & m1_c));
        end if;
    end process;
    p_wvd : process(clk)
    begin
        if rising_edge(clk) then
            if w_we(2) = '1' then
                r_wd(to_integer(w_wa)) <= std_logic_vector(w_wd);
            end if;
            s_dq <= r_wd(to_integer(w_bk & m6_d));
        end if;
    end process;
    p_wve : process(clk)
    begin
        if rising_edge(clk) then
            if w_we(2) = '1' then
                r_we(to_integer(w_wa)) <= std_logic_vector(w_wd);
            end if;
            s_eq <= r_we(to_integer(w_bk & m8_e));
        end if;
    end process;
    p_wvf : process(clk)
    begin
        if rising_edge(clk) then
            if w_we(3) = '1' then
                r_wf(to_integer(w_wa)) <= std_logic_vector(w_wd);
            end if;
            s_fq <= r_wf(to_integer(w_bk & m11_f));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The rays' clock, the rows. Three places in the store: the beam reads two, the third is being made. A row starts when its numbers are there and one of the
    -- three is free. Its first turn only prepares column 0; column c is written four turns after its own.
    ---------------------------------------------------------------------------
    m_st <= t(15) and n_f and not m_on and not (d_n(1) and d_n(0));

    p_mt : process(clk)
        variable v_ad : std_logic;
    begin
        if rising_edge(clk) then
            t(1 to 16) <= t(0 to 15);
            t(0) <= '0';
            if t(0 to 15) = x"0000" then
                t(0) <= '1';
            end if;

            v_ad := '0';
            if k_le = '1' and d_v = 3 then
                v_ad := '1';
            end if;
            if m_st = '1' then
                m_on <= '1';
                w_s  <= w_nx;
                w_nx <= f_nx(w_nx);
                m_wc <= to_signed(-6, 10);
            else
                if t(1) = '1' and m_wc = signed('0' & s_cl) then
                    m_on <= '0';
                end if;
                if t(16) = '1' then
                    m_wc <= m_wc + 1;
                end if;
            end if;
            if m_st = '1' then
                n_f <= '0';
            elsif w_rgo = '1' then
                n_f <= '1';
            end if;
            if m_st = '1' and v_ad = '0' then
                d_n <= d_n + 1;
            elsif m_st = '0' and v_ad = '1' then
                d_n <= d_n - 1;
            end if;
            if k_le = '1' then
                d_v <= d_v + 1;
            end if;
            if v_ad = '1' then
                d_a <= d_b;
                d_b <= f_nx(d_b);
            end if;
            if s_fld = '1' then
                d_v  <= "00";
                d_a  <= "00";
                d_b  <= "01";
                d_n  <= "00";
                w_nx <= "00";
                n_f  <= '0';
                m_on <= '0';
            end if;

            -- the row's numbers
            if m_st = '1' then
                a_yr <= n_yr;
                a_dx <= n_dx;
                a_xo <= n_xo;
                a_h0 <= n_h0;
                a_tp <= n_tp;
                a_hr <= n_hr;
                a_yp <= n_yp;
                a_w  <= n_w;
            end if;
            y_b1 <= unsigned(a_yr(8 downto 1)) - unsigned(a_yr(11 downto 4));
            y_br <= y_b1 + p_ph(1);
            y_d1 <= unsigned(a_yr(8 downto 1)) + unsigned(a_yr(9 downto 2));
            y_dr <= y_d1 + p_ph(3);
            q_rb <= a_hr(9 downto 4) + 1;
            if a_hr(9) = '1' and a_hr(4) = '1' then
                q_rb <= to_unsigned(33, 6);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Once a ray, one turn before its column is on the way. Six looks into one table: three slow waves along x (tongues of different height, x_hh; and the phase of
    -- the next look), x bent by the first wave of height (x_0w), the depth's shift that depends on x (x_zw).
    ---------------------------------------------------------------------------
    p_col : process(clk)
        variable v_a, v_b : unsigned(7 downto 0);
        variable v_x : signed(14 downto 0);
        variable v_q : signed(10 downto 0);
        variable v_c : signed(6 downto 0);
        variable v_l : unsigned(7 downto 0);
        variable v_m : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            if m_st = '1' then
                x_r <= n_xs & x"00";
            elsif t(8) = '1' then
                x_r <= x_r + signed('0' & a_dx);
            end if;
            v_x := x_r(22 downto 8);
            if s_sw(3) = '1' and v_x(14) = '1' then                       -- S10 Mirror
                v_x := not v_x;
            end if;
            if t(16) = '1' then
                x_l <= v_x + a_xo;
            end if;

            -- the looks: started at clocks 0, 1, 2, 5, 9, 10, there four clocks later (x_gq)
            v_a := p_ph(4);
            if t(1) = '1'  then v_a := p_ph(5); end if;
            if t(2) = '1'  then v_a := p_ph(6); end if;
            if t(5) = '1'  then v_a := a_yp; end if;
            if t(9) = '1'  then v_a := to_unsigned(157, 8); end if;
            if t(10) = '1' then v_a := to_unsigned(142, 8); end if;
            v_b := (others => '0');
            if t(1) = '1' or t(2) = '1' then v_b := unsigned(x_l(12 downto 5)); end if;
            if t(10) = '1' then v_b := unsigned(not x_0w(11 downto 4)); end if;
            x_gb <= v_a + v_b;
            v_b := unsigned(x_l(11 downto 4));
            if t(2) = '1'  then v_b := unsigned(x_l(10 downto 3)); end if;
            if t(3) = '1'  then v_b := unsigned(x_l(9 downto 2)); end if;
            if t(6) = '1'  then v_b := unsigned(x_aa(8 downto 1)); end if;
            if t(10) = '1' then v_b := unsigned(x_0w(9 downto 2)); end if;
            if t(11) = '1' then v_b := unsigned(x_0w(8 downto 1)); end if;
            x_ga <= x_gb + v_b;
            x_gq <= signed(s_gq);
            if t(4) = '1' then
                x_aa <= resize(x_gq, 9);
            elsif t(5) = '1' then
                x_aa <= x_aa + x_gq;
            end if;
            if t(6) = '1' then
                x_hh <= resize(x_aa, 10) + x_gq;
            end if;
            if t(9) = '1' then
                x_0w <= x_l + signed(std_logic_vector(x_gq) & '0');
            end if;
            if t(13) = '1' then
                x_zw <= resize(signed(std_logic_vector(x_gq) & '0'), 12) + (-864);
            elsif t(14) = '1' then
                x_zw <= x_zw + x_gq;
            end if;

            -- what the ray's later waves take from x
            x_z1 <= unsigned(x_zw(8 downto 1)) - unsigned(x_zw(11 downto 4));
            x_zc <= x_z1 + p_ph(2);
            x_e1 <= unsigned(x_0w(8 downto 1)) + unsigned(x_0w(9 downto 2));
            if t(6) = '1' then x_er <= x_e1 + 31; end if;
            if t(8) = '1' then x_0 <= x_0w; end if;
            x_f1 <= unsigned(x_0w(7 downto 0)) + unsigned(x_0w(10 downto 3));
            if t(9) = '1' then x_fr <= x_f1 + 204; end if;

            -- the heat at that place: down between two rows, then across between two columns, a bit of the weight a clock
            v_q := q_x + signed('0' & q_dx);
            if m_st = '1' then
                q_x  <= to_signed(-8, 11);
                q_ad <= '0';
                q_fs <= '1';
            elsif t(15) = '1' then
                q_x  <= v_q;
                q_ad <= v_q(4) xor q_x(4);
                q_fs <= '0';
            end if;
            v_c  := q_x(10 downto 4) + 1;
            q_c1 <= unsigned(v_c(5 downto 0));
            if unsigned(v_c(5 downto 0)) > s_lc then
                q_c1 <= s_lc;
            end if;
            v_l := q_vl;
            if q_ad = '1' then v_l := q_vr; end if;
            if q_fs = '1' then v_l := q_ac(9 downto 2); end if;
            if t(3) = '1' then
                q_a <= h_r;
            elsif t(9) = '1' then
                q_a  <= v_l;
                q_vl <= v_l;
            end if;
            if t(4) = '1' then
                q_b <= h_r;
            elsif t(9) = '1' then
                q_b  <= q_ac(9 downto 2);
                q_vr <= q_ac(9 downto 2);
            end if;
            v_l := q_a;
            if q_f(0) = '1' then v_l := q_b; end if;
            v_m := ('0' & q_ac) + ('0' & v_l & "00");
            if t(4) = '1' or t(10) = '1' then
                q_ac <= q_a & "00";
            elsif t(9) = '0' and t(15) = '0' then
                q_ac <= v_m(10 downto 1);
            end if;
            if t(4) = '1' then
                q_f <= a_hr(3 downto 0);
            elsif t(10) = '1' then
                q_f <= unsigned(q_x(3 downto 0));
            else
                q_f <= '0' & q_f(3 downto 1);
            end if;

            -- how wide the flame is there: the burner's or the heat's, and the tongues
            if t(15) = '1' then
                q_hv <= resize(signed('0' & q_ac(9 downto 1)), 11) + (-179);
                if s_sw(4) = '1' then
                    q_hv <= to_signed(-1024, 11);
                end if;
            end if;
            if t(16) = '1' then
                q_mx <= a_h0;
                if a_h0 < q_hv then
                    q_mx <= resize(q_hv, 13);
                end if;
            end if;
            if t(0) = '1' then
                q_hw <= resize(q_mx, 14) + x_hh;
                q_h2 <= q_h1;
            end if;
            if t(1) = '1' then
                q_h1 <= q_hw;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The 17 places of a ray. Place k is in m1_* at clock k + 1.
    ---------------------------------------------------------------------------
    p_ray : process(clk)
        variable v_9  : unsigned(8 downto 0);
        variable v_8  : unsigned(7 downto 0);
        variable v_w  : signed(15 downto 0);
        variable v_13 : unsigned(12 downto 0);
        variable v_12 : unsigned(11 downto 0);
        variable v_h  : signed(13 downto 0);
        variable v_n  : unsigned(9 downto 0);
        variable v_a, v_b, v_c : unsigned(14 downto 0);
        variable v_i  : unsigned(15 downto 0);
    begin
        if rising_edge(clk) then
            -- 1 .. 3: height bent by depth, sizes 1 and 1 / 1.75
            v_8 := m1_a;
            if t(0) = '1' then v_8 := p_ph(0); end if;
            m1_a <= v_8 + 24;
            v_8 := m1_c;
            if t(0) = '1' then v_8 := x_zc; end if;
            m1_c <= v_8 + 42;
            m3_a <= signed(s_aq);
            m3_c <= signed(s_cq);
            -- 4 .. 6: x bent by height, size 1 / 1.75
            m4_b <= y_br + unsigned(m3_a);
            m4_s <= resize(m3_a, 9) + m3_c;
            m5_s <= unsigned(m4_s(7 downto 0)) + unsigned(m4_s(8 downto 1));
            v_9  := ('0' & unsigned(m4_s(7 downto 0))) + ('0' & m4_s(8) & unsigned(m4_s(8 downto 2)));
            m_sl(5) <= signed(v_9(8 downto 2));
            m_sl(6 to 18) <= m_sl(5 to 17);
            m6_b <= signed(s_bq);
            -- 6 .. 8: and size 1 / 3
            m6_d <= y_dr + m5_s;
            m7_b <= ('0' & unsigned(m6_b(6 downto 0))) + ('0' & unsigned(m6_b(7 downto 1)));
            m7_b1 <= m6_b;
            m8_b <= m7_b1;
            m8_d <= signed(s_dq);
            -- 8 .. 10: depth bent by x, size 1 / 3
            m8_e  <= x_er + m7_b;
            m9_s  <= resize(m8_b, 9) + m8_d;
            m10_e <= signed(s_eq);
            m10_x <= unsigned(std_logic_vector(m9_s(6 downto 0)) & '0') + (m9_s(8) & unsigned(m9_s(8 downto 2)));
            m10_2 <= x_0 + signed(std_logic_vector(m9_s) & '0');
            -- 11 .. 13: and size 1 / 4.5
            m11_f <= x_fr + m10_x;
            m11_e <= m10_e;
            m12_e <= m11_e;
            m13_e <= m12_e;
            m13_f <= signed(s_fq);

            -- 11, 12: how far outside the burner's wall, 0 .. 1023; with the camera there is no wall
            v_w    := (m10_2(14) & m10_2) xor (15 downto 0 => m10_2(14));
            m11_w  <= v_w - f_s(a_w);
            m12_x  <= unsigned(m11_w(9 downto 0));
            if m11_w(14 downto 10) /= "00000" then
                m12_x <= (others => '1');
            end if;
            if m11_w(15) = '1' or s_sw(4) = '0' then
                m12_x <= (others => '0');
            end if;
            m13_x <= m12_x;
            m14_x <= m13_x;
            m15_x <= m14_x;
            m16_x <= m15_x;
            -- 14 .. 16: how deep, 0 .. 1023
            m14_s <= resize(m13_e, 9) + m13_f;
            if t(13) = '1' then
                m14_z <= x_zw + 96;
            else
                m14_z <= m14_z + 96;
            end if;
            m15_z <= resize(m14_z, 13) + signed(std_logic_vector(m14_s) & '0');
            v_13  := f_abs(m15_z);
            m16_z <= v_13(9 downto 0);
            if v_13(12 downto 10) /= "000" then
                m16_z <= (others => '1');
            end if;
            -- 17 .. 19: distance: the larger one + 3/8 of the smaller one
            if m16_x > m16_z then
                m17_g <= m16_x;
                m17_k <= m16_z;
            else
                m17_g <= m16_z;
                m17_k <= m16_x;
            end if;
            m18_g <= m17_g;
            v_12  := ("00" & m17_k) + ('0' & m17_k & '0');
            m18_k <= v_12(11 downto 3);
            m19_l <= ('0' & m18_g) + m18_k;
            -- 19 .. 21: F
            m19_h <= resize(signed(std_logic_vector(m_sl(18)) & '0'), 14) - q_h2;
            m20_f <= m19_h + signed('0' & m19_l);
            v_h   := m20_f;
            m21_f <= v_h(10 downto 2);
            if v_h(13) = '0' and v_h(12 downto 10) /= "000" then
                m21_f <= to_signed(255, 9);
            elsif v_h(13) = '1' and v_h(12 downto 10) /= "111" then
                m21_f <= to_signed(-256, 9);
            end if;
            -- 22 .. 24: P(F), and what both did since the place before
            m22_f <= m21_f;
            m23_f <= m22_f;
            m23_p <= signed(s_pfq(11 downto 0));
            m23_c <= unsigned(s_pfq(15 downto 12));
            m24_f <= m23_f;
            m24_p <= m23_p;
            m24_c <= m23_c;
            m24_d <= resize(m23_p, 13) - m24_p;
            m24_n <= resize(m23_f, 10) - m24_f;
            -- 25 .. 27
            v_13  := f_abs(m24_d);
            m25_d <= v_13(11 downto 0);
            v_n   := f_abs(m24_n);
            m25_n <= v_n(7 downto 0);
            if v_n(9 downto 8) /= "00" then
                m25_n <= (others => '1');
            end if;
            m25_0 <= '0';
            if m24_n = 0 then
                m25_0 <= '1';
            end if;
            m25_c <= m24_c;
            m26_d <= m25_d;
            if m25_0 = '1' then
                m26_d <= to_unsigned(C_DL(to_integer(m25_c)), 12);
            end if;
            m27_d <= m26_d;
            m27_m <= unsigned(s_rcq(5 downto 0));
            m27_s <= unsigned(s_rcq(8 downto 6));
            -- 28 .. 30: the quotient
            v_a := (others => '0');
            v_b := (others => '0');
            v_c := (others => '0');
            if m27_m(0) = '1' then v_a := "000" & m27_d; end if;
            if m27_m(1) = '1' then v_b := "00" & m27_d & '0'; end if;
            if m27_m(2) = '1' then v_c := '0' & m27_d & "00"; end if;
            m28_a <= v_a + v_b + v_c;
            v_a := (others => '0');
            v_b := (others => '0');
            v_c := (others => '0');
            if m27_m(3) = '1' then v_a := "000" & m27_d; end if;
            if m27_m(4) = '1' then v_b := "00" & m27_d & '0'; end if;
            if m27_m(5) = '1' then v_c := '0' & m27_d & "00"; end if;
            m28_b <= v_a + v_b + v_c;
            m28_s <= m27_s;
            m29_p <= ("000" & m28_a) + (m28_b & "000");
            m29_s <= m28_s;
            case to_integer(m29_s) is
                when 0      => m30_g <= m29_p(13 downto 2);
                when 1      => m30_g <= m29_p(14 downto 3);
                when 2      => m30_g <= m29_p(15 downto 4);
                when 3      => m30_g <= m29_p(16 downto 5);
                when 4      => m30_g <= m29_p(17 downto 6);
                when 5      => m30_g <= '0' & m29_p(17 downto 7);
                when 6      => m30_g <= "00" & m29_p(17 downto 8);
                when others => m30_g <= "000" & m29_p(17 downto 9);
            end case;
            -- 31: the front half (places 1 .. 8), then the back half (9 .. 16)
            v_i := m31_a;
            if t(5) = '1' then
                m31_n <= m31_a;
                v_i   := (others => '0');
            end if;
            if t(13) = '1' then
                m31_a <= (others => '0');
            else
                m31_a <= v_i + m30_g;
            end if;
        end if;
    end process;

    p_rpf : process(clk)
    begin
        if rising_edge(clk) then
            s_pfq <= r_pf(to_integer((not m21_f(8)) & unsigned(m21_f(7 downto 0))));
            s_rcq <= r_rc(to_integer(m25_n));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The logarithm (4 bits of octaves, 4 of the rest), a place a clock; the difference of the halves goes along, then three bits of difference / sum
    ---------------------------------------------------------------------------
    p_log : process(clk)
        variable v_r : signed(9 downto 0);
        variable v_t : signed(9 downto 0);
        variable v_a : unsigned(16 downto 0);
    begin
        if rising_edge(clk) then
            v_a := f_abs(l_x);
            if t(13) = '1' then
                l_s <= m31_n + m31_a;
                l_x <= signed('0' & m31_a) - signed('0' & m31_n);
                l_e <= (others => '1');
            elsif t(14) = '1' then
                l_d <= v_a(15 downto 0);
                l_n <= not l_x(16);
            elsif l_s(15) = '0' and l_e /= 0 then
                l_s <= l_s(14 downto 0) & '0';
                l_d <= l_d(14 downto 0) & '0';
                l_e <= l_e - 1;
            end if;

            v_t := resize(signed('0' & z_l), 10) + a_tp;
            if t(13) = '1' then
                z_l <= l_e & l_s(14 downto 11);
                z_s <= l_s(15 downto 8);
                z_n <= l_n;
            elsif t(14) = '1' then
                z_l <= unsigned(v_t(7 downto 0));
                if v_t(9) = '1' then
                    z_l <= (others => '0');
                elsif v_t(8) = '1' then
                    z_l <= (others => '1');
                end if;
            end if;
            v_r := signed(std_logic_vector'('0' & std_logic_vector(z_d) & '0')) - f_s(z_s);
            if t(13) = '1' then
                z_d <= l_d(15 downto 8);
            elsif v_r(9) = '0' then
                z_d <= unsigned(v_r(7 downto 0));
            else
                z_d <= z_d(6 downto 0) & '0';
            end if;
            z_q <= z_q(1 downto 0) & not v_r(9);

            z_we <= "0000";
            if t(0) = '1' and m_on = '1' and m_wc(9) = '0' then
                case w_s is
                    when "00"   => z_we(0) <= '1';
                    when "01"   => z_we(1) <= '1';
                    when others => z_we(2) <= '1';
                end case;
                z_we(3) <= not m_wc(0);
            end if;
            z_wa <= unsigned(m_wc(8 downto 0));
            z_wd <= std_logic_vector(z_l);
            z_wh <= z_n & (std_logic_vector(z_q) xor (2 downto 0 => not z_n));
        end if;
    end process;

    p_rl0 : process(clk)
    begin
        if rising_edge(clk) then
            if z_we(0) = '1' then
                r_l0(to_integer(z_wa)) <= z_wd;
            end if;
            s_l0q <= r_l0(to_integer(r_la));
        end if;
    end process;
    p_rl1 : process(clk)
    begin
        if rising_edge(clk) then
            if z_we(1) = '1' then
                r_l1(to_integer(z_wa)) <= z_wd;
            end if;
            s_l1q <= r_l1(to_integer(r_la));
        end if;
    end process;
    p_rl2 : process(clk)
    begin
        if rising_edge(clk) then
            if z_we(2) = '1' then
                r_l2(to_integer(z_wa)) <= z_wd;
            end if;
            s_l2q <= r_l2(to_integer(r_la));
        end if;
    end process;
    p_rhu : process(clk)
    begin
        if rising_edge(clk) then
            if z_we(3) = '1' then
                r_hu(to_integer(w_s & z_wa(8 downto 1))) <= z_wh;
            end if;
            s_huq <= r_hu(to_integer(r_ha));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The surface: down by the line of the row (d_v), across four pixels (the share: eight). fl and wf are at C_F.
    ---------------------------------------------------------------------------
    p_get : process(clk)
        variable v_b : unsigned(7 downto 0);
        variable v_4 : unsigned(3 downto 0);
        variable v_h : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            if s_x(1 downto 0) = "00" then
                r_la <= s_x(10 downto 2);
            end if;
            case d_a is
                when "00"   => i_a <= unsigned(s_l0q);
                when "01"   => i_a <= unsigned(s_l1q);
                when others => i_a <= unsigned(s_l2q);
            end case;
            case d_b is
                when "00"   => i_b <= unsigned(s_l0q);
                when "01"   => i_b <= unsigned(s_l1q);
                when others => i_b <= unsigned(s_l2q);
            end case;
            v_b := i_a;
            if d_v(0) = '1' then v_b := i_b; end if;
            i_m  <= ('0' & i_a) + v_b;
            i_a1 <= i_a;
            i_b1 <= i_b;
            v_b := i_a1;
            if d_v(1) = '1' then v_b := i_b1; end if;
            i_v  <= ('0' & i_m) + ('0' & v_b & '0');
            if s_x(1 downto 0) = "00" then
                i_n <= i_v;
                i_c <= i_n;
                i_d <= signed('0' & i_n) - signed('0' & i_c);
                fl  <= f_s(i_c) & "00";
            else
                fl  <= fl + i_d;
            end if;

            -- the share: its first column is fetched before the line begins
            v_h := (others => '0');
            if s_av(5) = '1' then
                v_h := s_x(10 downto 3) + 1;
            end if;
            if s_x(0) = '0' then
                r_ha <= d_a & v_h;
            else
                r_ha <= d_b & v_h;
            end if;
            r_hp <= r_hp(1) & s_x(0);
            if r_hp(2) = '0' then
                j_a <= unsigned(s_huq);
            else
                j_b <= unsigned(s_huq);
            end if;
            v_4 := j_a;
            if d_v(0) = '1' then v_4 := j_b; end if;
            j_m <= ('0' & j_a) + v_4;
            v_4 := j_a;
            if d_v(1) = '1' then v_4 := j_b; end if;
            j_v <= ('0' & j_m) + ('0' & v_4 & '0');
            if s_x(2 downto 0) = "000" then
                j_n <= j_v;
                j_c <= j_n;
                j_d <= signed('0' & j_n) - signed('0' & j_c);
                wf  <= f_s(j_c) & "000";
            else
                wf  <= wf + j_d;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- A pixel. fN = C_F + N.
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_g : signed(12 downto 0);
        variable v_y : unsigned(12 downto 0);
        variable v_c : signed(8 downto 0);
        variable v_e : signed(9 downto 0);
        variable v_t : signed(9 downto 0);
        variable v_2 : unsigned(4 downto 0);
        variable v_n : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            -- the camera's light, black = 0
            l_y <= unsigned(s_lvq(12 downto 3));                          -- C_P
            s_l <= (l_y(9 downto 6) - 1) & l_y(5 downto 0);
            if l_y(9 downto 6) = 0 then
                s_l <= (others => '0');
            end if;
            l2_l <= s_l;
            c0_c <= f_s(l2_l(9 downto 2)) + (-99);                        -- C_F
            c1_c <= f_mul(c0_c, p_kc);

            -- 1: contrast, gain. 32 = an octave
            if s_sw(2) = '1' then                                         -- S9 Threads
                v_g := shift_right(fl, 1);
            else
                v_g := shift_right(fl, 2);
            end if;
            f1_g <= v_g + p_gn;
            for c in 0 to 2 loop
                f1_w(c) <= f_mul(p_ew(c), unsigned(wf(8 downto 3)));
                -- 2: exposure of the three colours
                f2_e(c) <= resize(p_en(c), 10) + f1_w(c)(14 downto 6);
                -- 3, 4
                f3_i(c) <= f2_g + f2_e(c);
                f4_i(c) <= unsigned(f3_i(c)(8 downto 0));
                if f3_i(c)(12) = '1' then
                    f4_i(c) <= (others => '0');
                elsif f3_i(c)(11 downto 9) /= "000" then
                    f4_i(c) <= (others => '1');
                end if;
            end loop;
            f2_g <= f1_g + c1_c(12 downto 4);
            -- 6: 255 tanh
            f6_c(0) <= unsigned(s_t0q);
            f6_c(1) <= unsigned(s_t1q);
            f6_c(2) <= unsigned(s_t2q);
            -- 7 .. 9: light = (5 R + 9 G + 2 B) / 16
            f7_r <= ("000" & f6_c(0)) + ('0' & f6_c(0) & "00");
            f7_g <= ("0000" & f6_c(1)) + ('0' & f6_c(1) & "000");
            f7_a <= f6_c(0);
            f7_b <= f6_c(2);
            f8_s <= ('0' & f7_g) + f7_r;
            f8_a <= f7_a;
            f8_b <= f7_b;
            v_y  := f8_s + (f8_b & '0');
            f9_y <= v_y(11 downto 2);
            f9_a <= f8_a;
            f9_b <= f8_b;
            -- 10, 11: colour, Cb of the even and Cr of the odd pixels
            if p_av(C_F + 8) = '0' or p_av(C_F + 9) = '0' then
                f_od <= '0';
            else
                f_od <= not f_od;
            end if;
            if f_od = '1' then
                f10_d <= f_s(f9_a) - f_s(f9_y(9 downto 2));
            else
                f10_d <= f_s(f9_b) - f_s(f9_y(9 downto 2));
            end if;
            f10_y <= f9_y;
            f1_od <= f_od;
            v_c   := shift_right(f10_d, 1);
            if f1_od = '1' then v_c := f10_d; end if;
            v_n   := ('0' & unsigned(f10_d(7 downto 0))) + ('0' & unsigned(v_c(7 downto 0)));
            f11_c <= f10_d(8) & signed(v_n);                              -- (both have the same sign: it is not added)
            f11_y <= f10_y;
            f2_od <= f1_od;
            f3_od <= f2_od;

            -- the scene behind the fire: brighter where the fire is near
            v_t  := signed('0' & fl(12 downto 4)) + (-96);
            g1_g <= unsigned(v_t(7 downto 3));
            if v_t(9) = '1' then
                g1_g <= (others => '0');
            end if;
            g2_g <= g1_g;
            v_2  := '0' & p_g0;
            if g1_g > v_2 then
                g2_g <= v_2;
            end if;
            g3_g <= g2_g + p_g0;
            g_g(4 to 10) <= g3_g & g_g(4 to 9);
            b_y  <= unsigned(s_lcq(15 downto 8));                         -- C_F + 10
            b_c  <= s_lcq(7 downto 0);                                    -- C_F + 7
            b1_c <= b_c;
            b2_c <= b1_c;
            b3_c <= b2_c;
            b_yp <= f_mul(f_s(b_y), g_g(10));                             -- 11
            b_cp <= f_mul(signed(b3_c), g_g(10));

            -- 12, 13: together
            f12_y <= ('0' & f11_y) + unsigned(b_yp(12 downto 4));
            f12_c <= resize(f11_c, 11) + b_cp(12 downto 4);
            f13_y <= f12_y(9 downto 0);
            if f12_y(10) = '1' then
                f13_y <= (others => '1');
            end if;
            s_ey <= f13_y;
            v_e  := f12_c(9 downto 0);
            if f12_c(10) /= f12_c(9) then
                v_e := f12_c(10) & (8 downto 0 => not f12_c(10));
            end if;
            f13_c <= v_e;
            if f3_od = '1' then                                           -- a pair's two colours, there with its first pixel
                s_ev <= v_e;
                s_eu <= f13_c;
            end if;
        end if;
    end process;

    p_rth : process(clk)
    begin
        if rising_edge(clk) then
            s_t0q <= r_t0(to_integer(f4_i(0)));
            s_t1q <= r_t1(to_integer(f4_i(1)));
            s_t2q <= r_t2(to_integer(f4_i(2)));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The processor. Four clocks an instruction: address of the instruction, instruction, address of the number, number; it is used in the
    -- first clock of the next one, which waits while a multiplication (32 or 30) or a shift (2 a place) runs. Starts over at every field start.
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

    c_ad(C_PMA - 1 downto 5) <= unsigned(c_ir(C_PMA - 1 downto 5));
    c_ad(4 downto 2) <= unsigned(c_ir(4 downto 2) or (c_xr(4 downto 2) and (4 downto 2 => c_ir(11) and c_ir(10))));
    c_ad(1) <= c_ir(1) or (c_ir(11) and c_xr(1));
    c_ad(0) <= c_ir(0) or (c_ir(10) and c_xr(0));
    c_ng    <= c_ir(13) and not c_ir(15) and not c_ir(14);                -- sub
    c_ra    <= c_ad when c_ph(1) = '1' else c_pc;

    p_cpu : process(clk)
        variable v_m : std_logic_vector(15 downto 0);
        variable v_s : signed(17 downto 0);
    begin
        if rising_edge(clk) then
            -- numbers from outside (.in)
            case to_integer(c_ad(4 downto 0)) is
                when 0      => c_in <= '0' & registers_in(0) & "00000";
                when 1      => c_in <= '0' & registers_in(1) & "00000";
                when 2      => c_in <= '0' & registers_in(2) & "00000";
                when 3      => c_in <= '0' & registers_in(3) & "00000";
                when 4      => c_in <= '0' & registers_in(4) & "00000";
                when 5      => c_in <= '0' & registers_in(5) & "00000";
                when 7      => c_in <= '0' & registers_in(7) & "00000";
                when 8      => c_in <= s_sw(0) & "000000000000000";
                when 9      => c_in <= s_sw(1) & "000000000000000";
                when 10     => c_in <= s_sw(2) & "000000000000000";
                when 11     => c_in <= (not n_f) & "000000000000000";
                when 12     => c_in <= '0' & std_logic_vector(p_hi) & "00000";
                when 13     => c_in <= '0' & std_logic_vector(p_lo) & "00000";
                when 14     => c_in <= s_sw(4) & "000000000000000";
                when 15     => c_in <= s_sw(3) & "000000000000000";
                when 16     => c_in <= "000000" & std_logic_vector(s_dg);
                when 17     => c_in <= s_hf & "00000000";
                when 18     => c_in <= s_cx;
                when 19     => c_in <= "00000000" & std_logic_vector(k_dl) & "00";
                when 20     => c_in <= s_slow & "000000000000000";
                when others => c_in <= (others => '0');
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
            if c_ph = 3 then
                c_qq <= unsigned(c_a(15 downto 0));
            elsif c_cnt(0) = '1' then
                c_qq <= c_a(0) & c_qq(15 downto 1);
            end if;
        end if;
    end process;

    -- what it hands out (.out)
    w_x   <= c_ow and c_ir(8) and c_ir(4);
    w_par <= c_ow and c_ir(8) and c_ir(2);
    w_rgo <= c_ow and c_ir(8) and c_ir(1);
    w_td  <= c_ow and c_ir(7) and c_ir(2);
    w_tb  <= c_ow and c_ir(7) and c_ir(1);

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if w_x  = '1' then c_xr <= std_logic_vector(c_a(4 downto 0)); end if;
            if w_par = '1' then
                case to_integer(unsigned(c_xr)) is
                    when 0      => n_yr  <= c_a(13 downto 0);
                    when 1      => n_dx  <= unsigned(c_a(13 downto 0));
                    when 2      => n_xs  <= c_a(14 downto 0);
                    when 3      => n_xo  <= c_a(13 downto 0);
                    when 4      => n_h0  <= c_a(12 downto 0);
                    when 5      => n_tp  <= c_a(4 downto 0);
                    when 6      => n_hr  <= unsigned(c_a(9 downto 0));
                    when 7      => n_yp  <= unsigned(c_a(9 downto 2));
                    when 8      => n_w   <= unsigned(c_a(12 downto 0));
                    when 9      => p_gn  <= c_a(11 downto 0);
                    when 10     => p_kc  <= unsigned(c_a(3 downto 0));
                    when 11     => p_g0  <= unsigned(c_a(3 downto 0));
                    when 12     => p_thr <= unsigned(c_a(9 downto 0));
                    when 13     => p_gq  <= unsigned(c_a(6 downto 0));
                    when 14     => p_cap <= unsigned(c_a(7 downto 0));
                    when 15     => p_ls  <= unsigned(c_a(4 downto 0));
                    when 16     => p_en(0) <= c_a(8 downto 0);
                    when 17     => p_en(1) <= c_a(8 downto 0);
                    when 18     => p_en(2) <= c_a(8 downto 0);
                    when 19     => p_ew(0) <= c_a(8 downto 0);
                    when 20     => p_ew(1) <= c_a(8 downto 0);
                    when 21     => p_ew(2) <= c_a(8 downto 0);
                    when 22     => p_wd  <= std_logic_vector(c_a(1 downto 0));
                    when 24     => p_ph(0) <= unsigned(c_a(7 downto 0));
                    when 25     => p_ph(1) <= unsigned(c_a(7 downto 0));
                    when 26     => p_ph(2) <= unsigned(c_a(7 downto 0));
                    when 27     => p_ph(3) <= unsigned(c_a(7 downto 0));
                    when 28     => p_ph(4) <= unsigned(c_a(7 downto 0));
                    when 29     => p_ph(5) <= unsigned(c_a(7 downto 0));
                    when 30     => p_ph(6) <= unsigned(c_a(7 downto 0));
                    when others => null;
                end case;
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

