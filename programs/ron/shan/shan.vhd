-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Shan
-- Author:              czartroniks
--
-- The picture as an ink landscape. The incoming picture is boiled down to cells (8 pixels wide, 8 lines high), smoothed and
-- levelled; its brightness is distance, in two to eight steps. Where a nearer step starts there is a ridge, and from every ridge
-- the ink runs out down the slope into bare paper, in streaks when the brush is dry, with mist between the ranges and firs on
-- them. No picture pixel goes any further.
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end)
--   p_in      input latch, field start s_fld, counters, the line's place in its cell row
--   p_osc     the built-in picture for S11 = Osc: lit globes in soft hollows
--   p_src     cells -> two one-pole steps down, two across -> levels -> flip -> camera strength (one multiplier)
--   p_srv     counts the cells beyond a line, for the automatic levels
--   p_cpu     a tiny processor for everything that happens once a field: levels, smoothing, glides; then, until the next field starts,
--             it writes the picture's tables, tone by tone: colours, how light the ink is, how fast it runs out, streaks. Its
--             program is in this file, in the lines that start with "--|"; the table r_pm below them is made from those lines
--   p_dis     four rows of cells read back, a line at a time: tone and place in it, how deep the tone's range is, slope (one multiplier)
--   p_own     the program's own ranges, for K6 = 0 %; the sun's width
--   p_tile    a tile of roughness for the cells, the ridges' lines and the paper
--   p_mist    drifting mist
--   p_twa ..  the tables the processor writes
--   p_dst     for every column of 8 pixels, how much ink has run out since the ridge above, one line after the other
--   p_brs     streaks
--   p_fir     trees on the next nearer ridge
--   p_ink     the sum
--   p_col     grain, sun, seal, colour, paper
--   p_out     light to luma (white 767), [1 2 1] on Y, U and V, blanking gate, U / V swapped back
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it. "eN_", "bN_", "fN_" in the names mean the same.
--
--   t4  s4_y            t5  s5_l; s_x = the pixel's number (runs on after the line, stops at 2047)
--   t81 (C_T)           d_k   brightness x tones: tone 0 .. 7 (0 = sky, most = nearest) and the place in it, 14 bits
--                       d_bd  how deep the tone's range is here, in quarter pixels (10.3 bits, top value = flat)
--                       d_nl  how much of the slope points down, 64 = all of it: a ridge above (8.3 bits, signed)
--                       p_av(81) = the register holds a pixel
--   t84 ink lost since the ridge      t86 streaks, mist, the ridge's line      t88 wash, line      t89 the darker one      t90 firs
--   t91 grain      t93 palette address      t94 palette      t96 (C_E) s_ey, s_eu, s_ev        C_E + 4 = data_out
--
-- Cells: 240 x 135 at 1080 lines, 160 x 90 at 720, 90 x 72 at 576, 90 x 60 at 480 (four lines a cell when interlaced).
-- A cell row is drawn 2.5 cells lower than it came in (20 lines at 1080), and later still by the smoothing.
-- "Pixels" are pixels of a 1080-line picture everywhere, so the picture is the same at every size.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture shan of program_top is

    constant C_AV   : natural := 77;            -- the first stage of p_av
    constant C_T   : natural := 81;            -- the stage of d_k, d_bd, d_nl
    constant C_E   : natural := 96;            -- p_col's last stage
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

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r16  is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_r32  is array (0 to 255)  of std_logic_vector(31 downto 0);
    type t_r8   is array (0 to 511)  of std_logic_vector(7 downto 0);
    type t_r4   is array (0 to 1023) of std_logic_vector(3 downto 0);
    type t_ring is array (0 to 1023) of std_logic_vector(11 downto 0);
    type t_hex  is array (natural range <>) of std_logic_vector(127 downto 0);
    constant C_PMA : natural := 10;                                                      -- the processor's memory: 2 ** C_PMA words
    type t_pm   is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);

    signal r_rs  : t_r16  := (others => (others => '0'));   -- syncs alignment (13 spare bits)
    signal r_acc : t_r16  := (others => (others => '0'));   -- a cell row's running sums (2 spare bits)
    signal r_st  : t_r32  := (others => (others => '0'));   -- the two one-pole states down the screen (8 spare bits)
    signal r_rg  : t_ring := (others => (others => '0'));   -- four rows of finished cells
    signal r_cp  : t_r16  := (others => (others => '0'));   -- the top row once more, for the first lines of the next field (4 spare bits)
    signal r_ws  : t_r16  := (others => (others => '0'));   -- a column's tone and the ink lost below its ridge, on the line above
    -- written by the processor: tone, place
    signal r_is  : t_r16  := (others => (others => '0'));   -- ink lost from line to line, 32 columns
    signal r_tp  : t_r8   := (others => (others => '0'));   -- how light the ink is, from the ridge down to the foot
    signal r_br  : t_r8   := (others => (others => '0'));   -- streaks
    signal r_py  : t_r8   := (others => (others => '0'));   -- colour of 64 steps from full ink to paper: Y, Cb, Cr
    signal r_pu  : t_r8   := (others => (others => '0'));
    signal r_pv  : t_r8   := (others => (others => '0'));

    -- tables that never change, 128 bits a row
    -- mist: 32 x 32 points of 4 bits
    constant C_MI : t_hex(0 to 31) := (
        x"AACDEEDBAA863211112221100012478A",
        x"9ACDEEDCBA9642222223211111124789",
        x"99BDDDCCCBA765443444321111235789",
        x"89ABCBBBBA9766666665432222346788",
        x"789AA988877667777776543333456777",
        x"77776543345689887765434555556777",
        x"876532111147AA987654223566555677",
        x"876532111147AAA87765334566555678",
        x"997643222369BBA98888766676544578",
        x"A9987665569BCCCAAAAAAA9887643479",
        x"999999999ABDEDCBABBCCBBAA9854469",
        x"678ABCCCCDDEEEDBBBCDDDDDDCA86666",
        x"348BDDEEEEEFEEDCBCDEEEEEEECA8753",
        x"237BDEEFFFFFEEDCBCDEFFFFFEDB9752",
        x"238BDEEFEEEEEDCBABBCCDEEEECA8642",
        x"248BDEEEEEEDCBA988888ACDDDB97532",
        x"248BDEEEEEDCB975443347ACDCB96532",
        x"348CDEEEEDDBA731111247ADDDB97543",
        x"359CEEDDCCCB9510000158BDDDB98643",
        x"359CEEDCCCCB9410000269BDDDBA8653",
        x"248BDDDCBBBA730000026ACDEDCA8753",
        x"237ACCBA9986410000038ADFFFDBA853",
        x"1258A9866542100000169CEFFFECB952",
        x"11467753222111000038ACEFFFECA852",
        x"01245421111232211269CDFFFFEB9631",
        x"0013321111245653247ACEFFFFDA8520",
        x"0113322111246654348BCEFFFFDA7521",
        x"4445544333344544458ACDEFFEDA8654",
        x"A987777887533344458ABCCCDCBA9899",
        x"CBAA99AABA85333345799999998889AB",
        x"CBBBBCCCCB96322223566655544568AB",
        x"ABCDDDCBBA963211123432111112579A");
    -- the tile of roughness: 16 rows x 32, signed
    constant C_TL : t_hex(0 to 31) := (
        x"1C1B1407091206DABBBECCD0C9C5D4F2",
        x"03050E232A272B393E2E1A1307FAFC0F",
        x"060704F9F3F2EDDCCDCFD8D9CABFD0F2",
        x"04050D1F26262628262323220FFAF700",
        x"DADFE4DECBBBC2DEEDEBEDEBCFBACEF7",
        x"0D0C0F171D1E1907F8092C3414F3E9DF",
        x"BBC1CBCBB9A7B2DCF4F5F6F3D9C7E10E",
        x"252119140F0A03EBD8EE192301DDD1C2",
        x"C9C5C0C0B7ACB2CBDBDEE0E1E9FA183C",
        x"4D46362407F0EADBCDD8F2F9E9D7CFCA",
        x"E2D4BDBCB9B3B4BBC1C5C8CCF4274660",
        x"6B624E3405DFDAD4CBCBD4D8DBDBD8DE",
        x"E7DBC8C8C7C2C2C3C6CACDD1F8294658",
        x"5F5B4F390AE4E0DBD3D0D5D8DDDFDDE3",
        x"F3F3F4F9FAF7F4E9E0E1E6EA0121322E",
        x"283649421DFEFAF6EDE5E2E2E6EBEDF1",
        x"0F1622292A29230CF9F4F7F905161C07",
        x"F8133E472E16130E02F5ECEBF2FC050C",
        x"1E222A2F33362F15FAF3F8FBFD0303ED",
        x"DFF72132261818190FFAE9E6F8112020",
        x"1314171A252F290EEFEAF8FDF4ECE8D7",
        x"CDDDFC10110D12201DFEDFDAFA243322",
        x"11111113202C270DEEE9F8FDF0E5E1D3",
        x"CAD8F3080D0C12222000DCD6FA283722",
        x"2D28201D252D2C241100FAF8EBE0DFD8",
        x"D4E609212726282D2604DDD5F3192C2E",
        x"463C2920212428322E13F7EFE3D8DBDD",
        x"DDF41F3B4343423D3110E7DDF30E2139",
        x"3D331F120F1113191400EBE5DAD2D8E0",
        x"E3F71F3C454545443D21FDF401111C31",
        x"28231709090F09EFDBD6D7D7CFCAD5EB",
        x"F700142D3533353E3F2B11090703081C");
    -- the ridge of the program's own ranges, 256 places: step to the next (6 bits, signed), height (8)
    constant C_RD : t_hex(0 to 31) := (
        x"03000703050A020F021105130518071D",
        x"09240B2D0E38104609560B5F0A6A0774",
        x"097B0684068A0A90049A3F9E379D3594",
        x"35892F7E306D335D36503C4602420144",
        x"3C4500413A41373B3A323E2C022A062C",
        x"0832093A0943014C034D04500654065A",
        x"07600867046F04730577087C02843D86",
        x"3B833A7E3E783F763E753E7338713769",
        x"386039583D513E4E034C064F00553B55",
        x"0050055005553F5A0259085B0A630E6D",
        x"0F7B028A048C059009950B9E02A903AB",
        x"04AE03B202B501B737B830AF319F3490",
        x"3684397A3B733D6E3E6B3F693F680267",
        x"0369046C067008760A7E0488388C3B84",
        x"3D7F387C3D74027105730378387B3973",
        x"3C6C3D683F65026403660569096E0C77",
        x"048300870487048B038F039203950398",
        x"029B029D029F04A104A506A906AF06B5",
        x"01BB03BC01BF3BC03DBB01B806B90BBF",
        x"0BCA06D50BDB0DE603F33DF63EF33FF1",
        x"3FF03FEF00EE04EE01F205F307F833FF",
        x"33F237E539DC3BD53CD03FCC00CB3ECB",
        x"39C934C23AB63FB002AF02B13DB33DB0",
        x"3EAD3EAB3FA93EA83FA63EA53FA301A2",
        x"04A307A708AE37B634AD3AA1009B059B",
        x"09A00BA90CB43FC03ABF3BB937B434AB",
        x"3A9F3A993C933C8F3B8B3A863A803B7A",
        x"3D753F72027104730577067C08820B8A",
        x"0B9500A034A03794388B328330753465",
        x"3659374F39463B3F3C3A00363F363F35",
        x"023405363F3B013A023B013D353E3A33",
        x"392D3426381A3B123D0D3C0A3B063F01");
    -- ranges - 1, range a: foot of a (8 lines a step), brightness of a - 2; from 128 on half the sun's width on two lines
    constant C_NT : t_hex(0 to 31) := (
        x"00000000000000000000000000000000",
        x"7800000000A600000000000000000000",
        x"4B008C00006F00C40000000000000000",
        x"4B006C008C53009300D3000000000000",
        x"4B00610076438C7600A900DC00000000",
        x"4B005B006C377C628C8D00B700E20000",
        x"4B005800653072547F798C9D00C200E6",
        x"4BEA5600612A6C4A766A818A8CAA00CA",
        x"00000000000000000000000000000000",
        x"00000000000000000000000000000000",
        x"00000000000000000000000000000000",
        x"00000000000000000000000000000000",
        x"00000000000000000000000000000000",
        x"00000000000000000000000000000000",
        x"00000000000000000000000000000000",
        x"00000000000000000000000000000000",
        x"96969696969696969696969695959595",
        x"95959595949594949494939493939393",
        x"9292929291919191909090908F8F8E8F",
        x"8E8E8D8D8C8D8B8C8B8B8A8A89898888",
        x"87878686858584848383828280817F80",
        x"7E7F7D7D7B7C7A7B7879777875767474",
        x"727370716E6F6D6E6B6C696A67686465",
        x"626360615D5E5B5C5859555752544F51",
        x"4C4D484A444640423C3E373A32352C2F",
        x"24281B200C1500000000000000000000",
        x"00000000000000000000000000000000",
        x"00000000000000000000000000000000",
        x"00000000000000000000000000000000",
        x"00000000000000000000000000000000",
        x"00000000000000000000000000000000",
        x"00000000000000000000000000000000");
    -- half a cell of 48, rank of the ridge (4 = 0): for both rows of trees how far left of 32 (3 bits) and half the width at the foot - 1 (5)
    constant C_FI : t_hex(0 to 31) := (
        x"8D4A930FE0EDA5008D66930FE026A520",
        x"6766E00F0026922067AAE0AD006C9260",
        x"4BAAD1AD006C90604BE9D14B00E89040",
        x"26E9C94B20E8D1402606C9D52049D149",
        x"0A06A0D5E049A8490A0BA00FE00FA8ED",
        x"6C0B800FA00F4AED6C2D80F2A0884ACA",
        x"C42D40F2E088A7CAC4654007E0CFA790",
        x"0C65E00720CF86900C20E07220AB86E8",
        x"64206072B0AB00E8648060EBB0CC004F",
        x"EE8020EB4BCC0B4FEE80200F4BB20B2D",
        x"E980C00F66B2A62DE9E0C0AA6628A64E",
        x"28E020AA0D28674E28A020AD0DD36709",
        x"00A0C8AD91D390090040C872917290EE",
        x"A0409172C8724BEEA0C0910FC8CF4B2E",
        x"00C00F0FA9CF272E00C00F8EA9C6276A",
        x"40C00C8E2DC6206A40A50C722DEF2025",
        x"6AA5727291EF68256AA072CE910E68F1",
        x"C0A00FCE510ECBF1C04E0FAD51D1CB2E",
        x"0E4E28ADE7D1682E0EA52850E7A96887",
        x"A4A59350E8A96B87A426930AE8726BEE",
        x"8926F50A307280EE89A6F58C30D38088",
        x"20A6698C8FD3E08820ED69518FE7E0E0",
        x"CAEDD051F0E760E0CAEED0B3F08A60F0",
        x"C4EEF1B3D48A80F0C440F1C7D40680CA",
        x"6A40D1C7B40670CA6A47D151B4B270A8",
        x"E647A851B2B287A8E686A8F4B2308789",
        x"868671F40F306689866971800F306685",
        x"EE699180AB30A685EEAE9187AB20A6C7",
        x"E0AE5187602091C7E02451D260209168",
        x"892472D20020B168892672CA00E0B1E7",
        x"4C2660CA20E0E8E74C0960F12040E8E5",
        x"2C0930F1804030E52C4A300F80ED3000");

    function f_r16(h : t_hex) return t_r16 is
        variable v : t_r16;
    begin
        for i in v'range loop
            v(i) := h(i / 8)(127 - 16 * (i mod 8) downto 112 - 16 * (i mod 8));
        end loop;
        return v;
    end function;

    function f_r8(h : t_hex) return t_r8 is
        variable v : t_r8;
    begin
        for i in v'range loop
            v(i) := h(i / 16)(127 - 8 * (i mod 16) downto 120 - 8 * (i mod 16));
        end loop;
        return v;
    end function;

    function f_r4(h : t_hex) return t_r4 is
        variable v : t_r4;
    begin
        for i in v'range loop
            v(i) := h(i / 32)(127 - 4 * (i mod 32) downto 124 - 4 * (i mod 32));
        end loop;
        return v;
    end function;

    signal r_mi  : t_r4   := f_r4(C_MI);
    signal r_tl  : t_r8   := f_r8(C_TL);
    signal r_rd  : t_r16  := f_r16(C_RD);
    signal r_nt  : t_r16  := f_r16(C_NT);
    signal r_fi  : t_r16  := f_r16(C_FI);

    ---------------------------------------------------------------------------
    -- The processor's program and numbers. The lines that start with "--|" are the source; the table is made from them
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
    --| .in  lh 12               ; from one line of the field to the next, 4096 = a line of 1080
    --| .in  rub 13              ; S9: 0 or 8
    --| .out x 8 4
    --| .out thr 8 3
    --| .out low 8 2
    --| .out g 8 1
    --| .out b 8 0
    --| .out sh 7 4
    --| .out cam 7 3
    --| .out tm 7 2
    --| .out n 7 1
    --| .out mo 7 0
    --| .out dry 6 4
    --| .out wa 6 3              ; a table and a tone; the place in it is 0
    --| .out tab 6 2             ; a number into the table, then one place on. Waits while a line is being drawn
    --| .out x0 6 1
    --|
    --|         jmp  start
    --|
    --| .data
    --| .align 4
    --| h:      21056, 14720, 16352, 2048
    --| h5:     14720
    --| h6:     32736
    --|         0, 18016
    --| st:     512, 512, 512, 512
    --| sm1:    28869, 18498, 13738, 12313      ; 1.32 .. 4.84, 1.16 .. 3.42, 1.10 .. 2.78, 1.09 .. 2.59 (1080, 720, 576, 480)
    --| sm0:    5397, 4751, 4510, 4452
    --| xs:     256, 384, 512, 512
    --| xb:     0, 0, 240, 240
    --| tg:     4096, 4096
    --| us:     4096, 4096
    --| r:      23000, 8317
    --| y:      5836, 16138
    --| ph:     0
    --| fc:     2400
    --| e5:     14720
    --| ink:    18016
    --| mst:    14720
    --| dry:    16352
    --| rz:     6554
    --| cset:   0
    --| tq:     0
    --| tb:     0
    --| ts:     0
    --| g16:    0
    --| brs:    0
    --| un:     0
    --| tk:     0
    --| z:      0
    --| z8:     0
    --| z12:    0
    --| wad:    0
    --| cad:    0
    --| pof:    0
    --| cp:     0
    --| cw:     0
    --| cf:     0
    --| ck:     0
    --| e:      0
    --| e2:     0
    --| bs:     0
    --| i:      0
    --| lev:    0
    --| s1:     0
    --| u:      0
    --| w:      0
    --| s126:   0
    --| s56:    0
    --| sv:     777
    --| sc:     3001
    --| bv:     0
    --| bc:     0
    --| xv:     0
    --| t:      0
    --| q:      0
    --| zero:   0
    --| one:    1
    --| three:  3
    --| c8:     8
    --| ten:    10
    --| c14:    14
    --| c15:    15
    --| c16:    16
    --| c31:    31
    --| c32:    32
    --| c52:    52
    --| c63:    63
    --| c64:    64
    --| c120:   120
    --| c128:   128
    --| c244:   244
    --| c256:   256
    --| c512:   512
    --| c777:   777
    --| c788:   788
    --| c1014:  1014
    --| c1024:  1024
    --| c2048:  2048
    --| c3001:  3001
    --| c3072:  3072
    --| c3277:  3277
    --| c3584:  3584
    --| c3686:  3686
    --| c3932:  3932
    --| c4096:  4096
    --| c4710:  4710
    --| c8192:  8192
    --| c11904: 11904
    --| c16122: 16122
    --| cu0:    32394
    --| cm602:  -602
    --| c17039: 17039
    --| c25717: 25717
    --| c26624: 26624
    --| c26967: 26967
    --| cmax:   25952
    --| c36700: 36700
    --| c39552: 39552
    --| c40503: 40503
    --| c65:    42598
    --| c667:   43690
    --| c597:   39105
    --| c917:   60097
    --| c923:   60477
    --| c4000:  16#4000#
    --| c7fff:  16#7FFF#
    --| arz:    @rzt-1
    --| rzt:    32767, 16384, 10923, 8192, 6554, 5461, 4681
    --| acol:   @cols
    --| ; the eight sets of colours, then the same for the rubbing
    --| cols:   6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740, -7464, -5444, -6356, -6671, 6225, -7566, -6650, -6219      ; light, paper
    --|         2776, 2953, 3719, 3931, -4660, 12, 3893, 3345, -4779, -3219, -3344, -4003, 4194, -6122, -3974, -4092      ; light, pale wash
    --|         -2352, -1351, -750, -1662, 1519, -4700, -1629, -2233, 2776, 2953, 3719, 3931, -4660, 12, 3893, 3345      ; light, far ink
    --|         -7746, -5501, -6515, -6864, 7465, -7859, -6841, -6363, 6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740      ; light, near ink
    --|         -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835, -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835      ; light, seal and sun
    --|         -705, -1609, -1067, -173, 886, -3338, -659, -652, 138, 2035, -281, 860, 285, -33, -30, -511      ; Cb, paper
    --|         264, -2389, -2571, -43, 1737, -3186, -1371, -1598, 418, 1238, -1558, 1270, 1223, -665, -529, -1418      ; Cb, pale wash
    --|         635, 401, -2577, 1528, 1965, -1179, -934, -2113, 264, -2389, -2571, -43, 1737, -3186, -1371, -1598      ; Cb, far ink
    --|         154, 2261, -312, 956, 317, -37, -34, -568, -705, -1609, -1067, -173, 886, -3338, -659, -652      ; Cb, near ink
    --|         -1824, -1842, -1606, -452, -4190, -1751, -2040, -37, -1824, -1842, -1606, -452, -4190, -1751, -2040, -37      ; Cb, seal and sun
    --|         345, 748, 583, 361, -349, 1849, 133, 413, -69, -1115, 1106, 183, -231, 98, -456, 1789      ; Cr, paper
    --|         -478, 1618, 2006, 1646, -1051, 2157, -187, 2309, -401, -2171, 2333, 856, -981, 802, -792, 3337      ; Cr, pale wash
    --|         -667, -2933, 3236, 1390, -1574, 1370, -1026, 4441, -478, 1618, 2006, 1646, -1051, 2157, -187, 2309      ; Cr, far ink
    --|         -76, -1239, 1229, 203, -256, 108, -507, 1987, 345, 748, 583, 361, -349, 1849, 133, 413      ; Cr, near ink
    --|         4497, 4397, 4154, 4376, 2705, 4280, 4224, 108, 4497, 4397, 4154, 4376, 2705, 4280, 4224, 108      ; Cr, seal and sun
    --| .code
    --| ; ===== the tables of the picture, one piece of work after the other until the next field starts: un = 0 .. 7 the colours of a tone, 8 .. 15 its brush.
    --| ; A piece counts when it is finished. (This part writes some of its own instructions, so it stands low in the memory: a "ld" is its number's address)
    --| tabs:   st   rzp                 ; 32768 / (n - 1)
    --| rzp:    ld   0
    --|         st   rz
    --|         ld   h+3                 ; the set of colours, 8 further on for the rubbing
    --|         mul  c16
    --|         add  <rub
    --|         add  acol
    --|         st   cset
    --| ; what the slider does to the ink. 64 = 1/32 octave of light
    --|         ld   ink
    --|         mul  c3686
    --|         st   t
    --|         ld   c4710
    --|         sub  t
    --|         st   tq
    --|         add  tq
    --|         st   tq                  ; the far ranges are this much lighter (x 2)
    --|         ld   c1014
    --|         sub  t
    --|         jp   ta1
    --|         ld   zero
    --| ta1:    st   tb                  ; the near ones this much
    --|         ld   c7fff
    --|         sub  ink
    --|         mul  c11904
    --|         st   ts                  ; and the foot of a range, under the next ridge, this much more
    --|         ld   ink                 ; (1 - .246 ink) ^ 16: how fast the ink runs out down the slope
    --|         mul  c16122
    --|         st   t
    --|         ld   c7fff
    --|         sub  t
    --|         st   t
    --|         add  t
    --|         mul  t
    --|         st   t
    --|         add  t
    --|         mul  t
    --|         st   t
    --|         add  t
    --|         mul  t
    --|         st   t
    --|         add  t
    --|         mul  t
    --|         st   g16
    --|         ld   dry
    --|         mul  c26624
    --|         add  c2048
    --|         st   brs                 ; how much the streaks differ
    --| ; one piece. z = how near the tone is, 4096 = 1
    --| work:   ld   tk
    --|         mul  rz
    --|         sub  c4096
    --|         jn   wk1
    --|         ld   zero
    --| wk1:    add  c4096
    --|         st   z
    --|         ld   un
    --|         sub  c8
    --|         jp   brush
    --| ; ---- colours: 64 steps from full ink to paper, each 1/8 octave lighter than the one before. Row 0 is what lies over the sun
    --|         ld   cset
    --|         st   cad
    --|         ld   z
    --|         sub  one
    --|         jp   po1
    --|         ld   c3277
    --|         st   z
    --|         ld   c64
    --|         jmp  po2
    --| po1:    ld   zero
    --| po2:    st   pof
    --|         ld   z
    --|         add  z
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   z8
    --|         add  t
    --|         st   z12
    --|         ld   tk
    --|         st   wad
    --| chan:   ld   wad                 ; light, then Cb, then Cr
    --|         st   >wa
    --|         add  c1024
    --|         st   wad
    --|         ld   cad
    --|         add  pof
    --|         st   pa1
    --|         ld   cad
    --|         add  c16
    --|         st   pa2
    --|         add  c16
    --|         st   pa3
    --|         add  c16
    --|         st   pa4
    --|         add  c32
    --|         st   cad
    --| pa1:    ld   0
    --|         st   cp
    --| pa2:    ld   0
    --|         st   cw
    --| pa3:    ld   0
    --|         st   cf
    --| pa4:    ld   0
    --|         st   ck
    --|         ld   cf                  ; q = the wash at 0.4 of the ink: .35 paper + .65 (pale wash .. far ink)
    --|         sub  cw
    --|         st   t
    --|         ld   z12
    --|         mul  t
    --|         add  cw
    --|         sub  cp
    --|         st   t
    --|         ld   c65
    --|         mul  t
    --|         st   e2
    --|         add  cp
    --|         st   q
    --|         ld   ck                  ; full ink: far .. near
    --|         sub  cf
    --|         st   t
    --|         add  t
    --|         st   t
    --|         ld   z8
    --|         mul  t
    --|         add  cf
    --|         sub  q
    --|         st   t
    --|         ld   c667
    --|         mul  t
    --|         st   bs
    --|         ld   q
    --|         sub  bs
    --|         st   bs
    --|         ld   c597
    --|         mul  t
    --|         add  t
    --|         st   e
    --|         ld   ten
    --|         st   i
    --| pl1:    ld   e                   ; from full ink to q
    --|         add  bs
    --|         add  c32
    --|         st   >tab
    --|         ld   c917
    --|         mul  e
    --|         st   e
    --|         ld   i
    --|         sub  one
    --|         st   i
    --|         jp   pl1
    --|         ld   c923
    --|         mul  e2
    --|         st   e
    --|         ld   c52
    --|         st   i
    --| pl2:    ld   e                   ; from q to paper
    --|         add  cp
    --|         add  c32
    --|         st   >tab
    --|         ld   c917
    --|         mul  e
    --|         st   e
    --|         ld   i
    --|         sub  one
    --|         st   i
    --|         jp   pl2
    --|         ld   wad
    --|         sub  tk
    --|         sub  c3072
    --|         jn   chan
    --|         jmp  done
    --| ; ---- the brush. Table 3: how light the ink is, from the foot of a range, just above the next ridge (0), up to its own ridge (63)
    --| brush:  ld   tk
    --|         add  c3072
    --|         st   >wa
    --|         add  c1024
    --|         st   wad
    --|         ld   c4096
    --|         sub  z
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         mul  tq
    --|         add  tb
    --|         add  c32
    --|         st   lev
    --|         ld   ts
    --|         st   s1
    --|         ld   z
    --|         sub  c3932               ; (nothing stands before the nearest range)
    --|         jn   tp0
    --|         ld   zero
    --|         st   s1
    --| tp0:    ld   cu0
    --|         st   u
    --|         ld   c63
    --|         st   i
    --| tp1:    ld   u                   ; s1 x (3 u^2 - 2 u^3)
    --|         jp   tp2
    --|         ld   zero
    --|         jmp  tp3
    --| tp2:    add  u
    --|         mul  u
    --|         st   t
    --|         add  t
    --|         mul  u
    --|         st   q
    --|         ld   t
    --|         sub  q
    --|         add  t
    --|         sub  q
    --|         add  t
    --|         st   t
    --|         add  t
    --|         mul  s1
    --| tp3:    add  lev
    --|         st   >tab
    --|         ld   u
    --|         sub  c788
    --|         st   u
    --|         ld   i
    --|         sub  one
    --|         st   i
    --|         jp   tp1
    --| ; table 4: how much ink is lost from one line to the next, a different amount in every column
    --|         ld   wad
    --|         st   >wa
    --|         add  c1024
    --|         st   wad
    --|         ld   z
    --|         add  z
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         mul  c26967
    --|         st   s56
    --|         ld   t
    --|         add  t
    --|         st   w                   ; 16 z: where the row of columns starts
    --|         ld   c39552
    --|         sub  s56
    --|         sub  s56
    --|         mul  g16
    --|         st   t
    --|         add  t
    --|         mul  <lh
    --|         st   t
    --|         add  t
    --|         st   t
    --|         ld   c17039
    --|         mul  t
    --|         add  t
    --|         st   s126
    --|         ld   c36700
    --|         mul  t
    --|         st   s56
    --|         ld   c31
    --|         st   i
    --| st1:    ld   w
    --|         mul  s126
    --|         add  s56
    --|         st   >tab
    --|         ld   w
    --|         add  c40503
    --|         st   w
    --|         ld   i
    --|         sub  one
    --|         st   i
    --|         jp   st1
    --| ; table 5: the streaks, one long row of numbers through all tones
    --|         ld   wad
    --|         st   >wa
    --|         ld   z
    --|         sub  one
    --|         jp   br0
    --|         ld   c777
    --|         st   sv
    --|         ld   c3001
    --|         st   sc
    --| br0:    ld   sv
    --|         st   bv
    --|         ld   sc
    --|         st   bc
    --|         ld   c63
    --|         st   i
    --| br1:    ld   brs
    --|         mul  bv
    --|         add  c3584               ; (never under -56)
    --|         jp   br2
    --|         ld   zero
    --| br2:    sub  c3584
    --|         st   >tab
    --|         ld   bv
    --|         add  bc
    --|         st   bv
    --|         ld   bc
    --|         add  c25717
    --|         st   bc
    --|         ld   i
    --|         sub  one
    --|         st   i
    --|         jp   br1
    --|         ld   bv
    --|         st   sv
    --|         ld   bc
    --|         st   sc
    --| done:   ld   un
    --|         sub  c15
    --|         jp   dn1
    --|         add  c16
    --| dn1:    st   un
    --|         ld   tk
    --|         add  c8192
    --|         st   tk
    --|         jmp  work
    --|
    --| ; ===== once a field
    --| start:  ld   fc
    --|         add  <ft
    --|         st   fc
    --|         st   >tm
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
    --| ; smoothing: r+1 = 1/step, 4096 = 1: sm0 + sm1 / 2 x the square of K5, which glides
    --|         ld   h5
    --|         sub  e5
    --|         shr  2
    --|         add  e5
    --|         st   e5
    --|         ld   <cls
    --|         st   >x
    --|         ld   e5
    --|         add  e5
    --|         mul  e5
    --|         mul  sm1[x]
    --|         add  sm0[x]
    --|         st   r+1
    --|         sub  c4096
    --|         st   >sh                 ; delay across: 16 (1/step - 1) pixels
    --|         mul  xs[x]               ; the program's own ranges start that much further left (SD: 240 further right)
    --|         st   t
    --|         ld   xb[x]
    --|         sub  t
    --|         st   >x0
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
    --| ; ink, mist and brush glide
    --|         ld   h5+3
    --|         sub  ink
    --|         shr  2
    --|         add  ink
    --|         st   ink
    --|         ld   h+1
    --|         sub  mst
    --|         shr  2
    --|         add  mst
    --|         st   mst
    --|         ld   h+2
    --|         sub  dry
    --|         shr  2
    --|         add  dry
    --|         st   dry
    --| ; the picture's own numbers: how many ranges, where the mist starts, how dry the brush is
    --|         mul  c120
    --|         st   >dry                ; 0 .. 59
    --|         ld   mst
    --|         mul  cm602
    --|         add  c244
    --|         st   >mo
    --|         ld   h
    --|         mul  c14
    --|         add  one
    --|         st   >n                  ; ranges - 1: 1 .. 7
    --|         add  arz
    --|         jmp  tabs
    --
    signal r_pm : t_pm := (
        -- <<< made from the lines above
        x"C2BA",  -- 000        jmp  start
        x"0000",  -- 001
        x"0000",  -- 002
        x"0000",  -- 003
        x"5240",  -- 004 h      21056, 14720, 16352, 2048
        x"3980",  -- 005        21056, 14720, 16352, 2048
        x"3FE0",  -- 006        21056, 14720, 16352, 2048
        x"0800",  -- 007        21056, 14720, 16352, 2048
        x"3980",  -- 008 h5     14720
        x"7FE0",  -- 009 h6     32736
        x"0000",  -- 010        0, 18016
        x"4660",  -- 011        0, 18016
        x"0200",  -- 012 st     512, 512, 512, 512
        x"0200",  -- 013        512, 512, 512, 512
        x"0200",  -- 014        512, 512, 512, 512
        x"0200",  -- 015        512, 512, 512, 512
        x"70C5",  -- 016 sm1    28869, 18498, 13738, 12313
        x"4842",  -- 017        28869, 18498, 13738, 12313
        x"35AA",  -- 018        28869, 18498, 13738, 12313
        x"3019",  -- 019        28869, 18498, 13738, 12313
        x"1515",  -- 020 sm0    5397, 4751, 4510, 4452
        x"128F",  -- 021        5397, 4751, 4510, 4452
        x"119E",  -- 022        5397, 4751, 4510, 4452
        x"1164",  -- 023        5397, 4751, 4510, 4452
        x"0100",  -- 024 xs     256, 384, 512, 512
        x"0180",  -- 025        256, 384, 512, 512
        x"0200",  -- 026        256, 384, 512, 512
        x"0200",  -- 027        256, 384, 512, 512
        x"0000",  -- 028 xb     0, 0, 240, 240
        x"0000",  -- 029        0, 0, 240, 240
        x"00F0",  -- 030        0, 0, 240, 240
        x"00F0",  -- 031        0, 0, 240, 240
        x"1000",  -- 032 tg     4096, 4096
        x"1000",  -- 033        4096, 4096
        x"1000",  -- 034 us     4096, 4096
        x"1000",  -- 035        4096, 4096
        x"59D8",  -- 036 r      23000, 8317
        x"207D",  -- 037        23000, 8317
        x"16CC",  -- 038 y      5836, 16138
        x"3F0A",  -- 039        5836, 16138
        x"0000",  -- 040 ph     0
        x"0960",  -- 041 fc     2400
        x"3980",  -- 042 e5     14720
        x"4660",  -- 043 ink    18016
        x"3980",  -- 044 mst    14720
        x"3FE0",  -- 045 dry    16352
        x"199A",  -- 046 rz     6554
        x"0000",  -- 047 cset   0
        x"0000",  -- 048 tq     0
        x"0000",  -- 049 tb     0
        x"0000",  -- 050 ts     0
        x"0000",  -- 051 g16    0
        x"0000",  -- 052 brs    0
        x"0000",  -- 053 un     0
        x"0000",  -- 054 tk     0
        x"0000",  -- 055 z      0
        x"0000",  -- 056 z8     0
        x"0000",  -- 057 z12    0
        x"0000",  -- 058 wad    0
        x"0000",  -- 059 cad    0
        x"0000",  -- 060 pof    0
        x"0000",  -- 061 cp     0
        x"0000",  -- 062 cw     0
        x"0000",  -- 063 cf     0
        x"0000",  -- 064 ck     0
        x"0000",  -- 065 e      0
        x"0000",  -- 066 e2     0
        x"0000",  -- 067 bs     0
        x"0000",  -- 068 i      0
        x"0000",  -- 069 lev    0
        x"0000",  -- 070 s1     0
        x"0000",  -- 071 u      0
        x"0000",  -- 072 w      0
        x"0000",  -- 073 s126   0
        x"0000",  -- 074 s56    0
        x"0309",  -- 075 sv     777
        x"0BB9",  -- 076 sc     3001
        x"0000",  -- 077 bv     0
        x"0000",  -- 078 bc     0
        x"0000",  -- 079 xv     0
        x"0000",  -- 080 t      0
        x"0000",  -- 081 q      0
        x"0000",  -- 082 zero   0
        x"0001",  -- 083 one    1
        x"0003",  -- 084 three  3
        x"0008",  -- 085 c8     8
        x"000A",  -- 086 ten    10
        x"000E",  -- 087 c14    14
        x"000F",  -- 088 c15    15
        x"0010",  -- 089 c16    16
        x"001F",  -- 090 c31    31
        x"0020",  -- 091 c32    32
        x"0034",  -- 092 c52    52
        x"003F",  -- 093 c63    63
        x"0040",  -- 094 c64    64
        x"0078",  -- 095 c120   120
        x"0080",  -- 096 c128   128
        x"00F4",  -- 097 c244   244
        x"0100",  -- 098 c256   256
        x"0200",  -- 099 c512   512
        x"0309",  -- 100 c777   777
        x"0314",  -- 101 c788   788
        x"03F6",  -- 102 c1014  1014
        x"0400",  -- 103 c1024  1024
        x"0800",  -- 104 c2048  2048
        x"0BB9",  -- 105 c3001  3001
        x"0C00",  -- 106 c3072  3072
        x"0CCD",  -- 107 c3277  3277
        x"0E00",  -- 108 c3584  3584
        x"0E66",  -- 109 c3686  3686
        x"0F5C",  -- 110 c3932  3932
        x"1000",  -- 111 c4096  4096
        x"1266",  -- 112 c4710  4710
        x"2000",  -- 113 c8192  8192
        x"2E80",  -- 114 c11904 11904
        x"3EFA",  -- 115 c16122 16122
        x"7E8A",  -- 116 cu0    32394
        x"FDA6",  -- 117 cm602  -602
        x"428F",  -- 118 c17039 17039
        x"6475",  -- 119 c25717 25717
        x"6800",  -- 120 c26624 26624
        x"6957",  -- 121 c26967 26967
        x"6560",  -- 122 cmax   25952
        x"8F5C",  -- 123 c36700 36700
        x"9A80",  -- 124 c39552 39552
        x"9E37",  -- 125 c40503 40503
        x"A666",  -- 126 c65    42598
        x"AAAA",  -- 127 c667   43690
        x"98C1",  -- 128 c597   39105
        x"EAC1",  -- 129 c917   60097
        x"EC3D",  -- 130 c923   60477
        x"4000",  -- 131 c4000  16#4000#
        x"7FFF",  -- 132 c7fff  16#7FFF#
        x"0085",  -- 133 arz    @rzt-1
        x"7FFF",  -- 134 rzt    32767, 16384, 10923, 8192, 6554, 5461, 4681
        x"4000",  -- 135        32767, 16384, 10923, 8192, 6554, 5461, 4681
        x"2AAB",  -- 136        32767, 16384, 10923, 8192, 6554, 5461, 4681
        x"2000",  -- 137        32767, 16384, 10923, 8192, 6554, 5461, 4681
        x"199A",  -- 138        32767, 16384, 10923, 8192, 6554, 5461, 4681
        x"1555",  -- 139        32767, 16384, 10923, 8192, 6554, 5461, 4681
        x"1249",  -- 140        32767, 16384, 10923, 8192, 6554, 5461, 4681
        x"008E",  -- 141 acol   @cols
        x"1984",  -- 142 cols   6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740, -7464, -5444, -6356, -6671, 6225, -7566, -6650, -6219
        x"1629",  -- 143        6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740, -7464, -5444, -6356, -6671, 6225, -7566, -6650, -6219
        x"18BA",  -- 144        6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740, -7464, -5444, -6356, -6671, 6225, -7566, -6650, -6219
        x"1A6A",  -- 145        6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740, -7464, -5444, -6356, -6671, 6225, -7566, -6650, -6219
        x"E4C2",  -- 146        6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740, -7464, -5444, -6356, -6671, 6225, -7566, -6650, -6219
        x"0A4B",  -- 147        6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740, -7464, -5444, -6356, -6671, 6225, -7566, -6650, -6219
        x"1964",  -- 148        6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740, -7464, -5444, -6356, -6671, 6225, -7566, -6650, -6219
        x"1A54",  -- 149        6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740, -7464, -5444, -6356, -6671, 6225, -7566, -6650, -6219
        x"E2D8",  -- 150        6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740, -7464, -5444, -6356, -6671, 6225, -7566, -6650, -6219
        x"EABC",  -- 151        6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740, -7464, -5444, -6356, -6671, 6225, -7566, -6650, -6219
        x"E72C",  -- 152        6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740, -7464, -5444, -6356, -6671, 6225, -7566, -6650, -6219
        x"E5F1",  -- 153        6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740, -7464, -5444, -6356, -6671, 6225, -7566, -6650, -6219
        x"1851",  -- 154        6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740, -7464, -5444, -6356, -6671, 6225, -7566, -6650, -6219
        x"E272",  -- 155        6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740, -7464, -5444, -6356, -6671, 6225, -7566, -6650, -6219
        x"E606",  -- 156        6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740, -7464, -5444, -6356, -6671, 6225, -7566, -6650, -6219
        x"E7B5",  -- 157        6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740, -7464, -5444, -6356, -6671, 6225, -7566, -6650, -6219
        x"0AD8",  -- 158        2776, 2953, 3719, 3931, -4660, 12, 3893, 3345, -4779, -3219, -3344, -4003, 4194, -6122, -3974, -4092
        x"0B89",  -- 159        2776, 2953, 3719, 3931, -4660, 12, 3893, 3345, -4779, -3219, -3344, -4003, 4194, -6122, -3974, -4092
        x"0E87",  -- 160        2776, 2953, 3719, 3931, -4660, 12, 3893, 3345, -4779, -3219, -3344, -4003, 4194, -6122, -3974, -4092
        x"0F5B",  -- 161        2776, 2953, 3719, 3931, -4660, 12, 3893, 3345, -4779, -3219, -3344, -4003, 4194, -6122, -3974, -4092
        x"EDCC",  -- 162        2776, 2953, 3719, 3931, -4660, 12, 3893, 3345, -4779, -3219, -3344, -4003, 4194, -6122, -3974, -4092
        x"000C",  -- 163        2776, 2953, 3719, 3931, -4660, 12, 3893, 3345, -4779, -3219, -3344, -4003, 4194, -6122, -3974, -4092
        x"0F35",  -- 164        2776, 2953, 3719, 3931, -4660, 12, 3893, 3345, -4779, -3219, -3344, -4003, 4194, -6122, -3974, -4092
        x"0D11",  -- 165        2776, 2953, 3719, 3931, -4660, 12, 3893, 3345, -4779, -3219, -3344, -4003, 4194, -6122, -3974, -4092
        x"ED55",  -- 166        2776, 2953, 3719, 3931, -4660, 12, 3893, 3345, -4779, -3219, -3344, -4003, 4194, -6122, -3974, -4092
        x"F36D",  -- 167        2776, 2953, 3719, 3931, -4660, 12, 3893, 3345, -4779, -3219, -3344, -4003, 4194, -6122, -3974, -4092
        x"F2F0",  -- 168        2776, 2953, 3719, 3931, -4660, 12, 3893, 3345, -4779, -3219, -3344, -4003, 4194, -6122, -3974, -4092
        x"F05D",  -- 169        2776, 2953, 3719, 3931, -4660, 12, 3893, 3345, -4779, -3219, -3344, -4003, 4194, -6122, -3974, -4092
        x"1062",  -- 170        2776, 2953, 3719, 3931, -4660, 12, 3893, 3345, -4779, -3219, -3344, -4003, 4194, -6122, -3974, -4092
        x"E816",  -- 171        2776, 2953, 3719, 3931, -4660, 12, 3893, 3345, -4779, -3219, -3344, -4003, 4194, -6122, -3974, -4092
        x"F07A",  -- 172        2776, 2953, 3719, 3931, -4660, 12, 3893, 3345, -4779, -3219, -3344, -4003, 4194, -6122, -3974, -4092
        x"F004",  -- 173        2776, 2953, 3719, 3931, -4660, 12, 3893, 3345, -4779, -3219, -3344, -4003, 4194, -6122, -3974, -4092
        x"F6D0",  -- 174        -2352, -1351, -750, -1662, 1519, -4700, -1629, -2233, 2776, 2953, 3719, 3931, -4660, 12, 3893, 3345
        x"FAB9",  -- 175        -2352, -1351, -750, -1662, 1519, -4700, -1629, -2233, 2776, 2953, 3719, 3931, -4660, 12, 3893, 3345
        x"FD12",  -- 176        -2352, -1351, -750, -1662, 1519, -4700, -1629, -2233, 2776, 2953, 3719, 3931, -4660, 12, 3893, 3345
        x"F982",  -- 177        -2352, -1351, -750, -1662, 1519, -4700, -1629, -2233, 2776, 2953, 3719, 3931, -4660, 12, 3893, 3345
        x"05EF",  -- 178        -2352, -1351, -750, -1662, 1519, -4700, -1629, -2233, 2776, 2953, 3719, 3931, -4660, 12, 3893, 3345
        x"EDA4",  -- 179        -2352, -1351, -750, -1662, 1519, -4700, -1629, -2233, 2776, 2953, 3719, 3931, -4660, 12, 3893, 3345
        x"F9A3",  -- 180        -2352, -1351, -750, -1662, 1519, -4700, -1629, -2233, 2776, 2953, 3719, 3931, -4660, 12, 3893, 3345
        x"F747",  -- 181        -2352, -1351, -750, -1662, 1519, -4700, -1629, -2233, 2776, 2953, 3719, 3931, -4660, 12, 3893, 3345
        x"0AD8",  -- 182        -2352, -1351, -750, -1662, 1519, -4700, -1629, -2233, 2776, 2953, 3719, 3931, -4660, 12, 3893, 3345
        x"0B89",  -- 183        -2352, -1351, -750, -1662, 1519, -4700, -1629, -2233, 2776, 2953, 3719, 3931, -4660, 12, 3893, 3345
        x"0E87",  -- 184        -2352, -1351, -750, -1662, 1519, -4700, -1629, -2233, 2776, 2953, 3719, 3931, -4660, 12, 3893, 3345
        x"0F5B",  -- 185        -2352, -1351, -750, -1662, 1519, -4700, -1629, -2233, 2776, 2953, 3719, 3931, -4660, 12, 3893, 3345
        x"EDCC",  -- 186        -2352, -1351, -750, -1662, 1519, -4700, -1629, -2233, 2776, 2953, 3719, 3931, -4660, 12, 3893, 3345
        x"000C",  -- 187        -2352, -1351, -750, -1662, 1519, -4700, -1629, -2233, 2776, 2953, 3719, 3931, -4660, 12, 3893, 3345
        x"0F35",  -- 188        -2352, -1351, -750, -1662, 1519, -4700, -1629, -2233, 2776, 2953, 3719, 3931, -4660, 12, 3893, 3345
        x"0D11",  -- 189        -2352, -1351, -750, -1662, 1519, -4700, -1629, -2233, 2776, 2953, 3719, 3931, -4660, 12, 3893, 3345
        x"E1BE",  -- 190        -7746, -5501, -6515, -6864, 7465, -7859, -6841, -6363, 6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740
        x"EA83",  -- 191        -7746, -5501, -6515, -6864, 7465, -7859, -6841, -6363, 6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740
        x"E68D",  -- 192        -7746, -5501, -6515, -6864, 7465, -7859, -6841, -6363, 6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740
        x"E530",  -- 193        -7746, -5501, -6515, -6864, 7465, -7859, -6841, -6363, 6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740
        x"1D29",  -- 194        -7746, -5501, -6515, -6864, 7465, -7859, -6841, -6363, 6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740
        x"E14D",  -- 195        -7746, -5501, -6515, -6864, 7465, -7859, -6841, -6363, 6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740
        x"E547",  -- 196        -7746, -5501, -6515, -6864, 7465, -7859, -6841, -6363, 6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740
        x"E725",  -- 197        -7746, -5501, -6515, -6864, 7465, -7859, -6841, -6363, 6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740
        x"1984",  -- 198        -7746, -5501, -6515, -6864, 7465, -7859, -6841, -6363, 6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740
        x"1629",  -- 199        -7746, -5501, -6515, -6864, 7465, -7859, -6841, -6363, 6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740
        x"18BA",  -- 200        -7746, -5501, -6515, -6864, 7465, -7859, -6841, -6363, 6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740
        x"1A6A",  -- 201        -7746, -5501, -6515, -6864, 7465, -7859, -6841, -6363, 6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740
        x"E4C2",  -- 202        -7746, -5501, -6515, -6864, 7465, -7859, -6841, -6363, 6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740
        x"0A4B",  -- 203        -7746, -5501, -6515, -6864, 7465, -7859, -6841, -6363, 6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740
        x"1964",  -- 204        -7746, -5501, -6515, -6864, 7465, -7859, -6841, -6363, 6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740
        x"1A54",  -- 205        -7746, -5501, -6515, -6864, 7465, -7859, -6841, -6363, 6532, 5673, 6330, 6762, -6974, 2635, 6500, 6740
        x"F2EB",  -- 206        -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835, -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835
        x"F590",  -- 207        -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835, -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835
        x"F122",  -- 208        -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835, -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835
        x"F7B3",  -- 209        -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835, -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835
        x"0E42",  -- 210        -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835, -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835
        x"F052",  -- 211        -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835, -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835
        x"F6AE",  -- 212        -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835, -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835
        x"E54D",  -- 213        -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835, -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835
        x"F2EB",  -- 214        -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835, -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835
        x"F590",  -- 215        -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835, -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835
        x"F122",  -- 216        -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835, -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835
        x"F7B3",  -- 217        -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835, -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835
        x"0E42",  -- 218        -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835, -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835
        x"F052",  -- 219        -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835, -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835
        x"F6AE",  -- 220        -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835, -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835
        x"E54D",  -- 221        -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835, -3349, -2672, -3806, -2125, 3650, -4014, -2386, -6835
        x"FD3F",  -- 222        -705, -1609, -1067, -173, 886, -3338, -659, -652, 138, 2035, -281, 860, 285, -33, -30, -511
        x"F9B7",  -- 223        -705, -1609, -1067, -173, 886, -3338, -659, -652, 138, 2035, -281, 860, 285, -33, -30, -511
        x"FBD5",  -- 224        -705, -1609, -1067, -173, 886, -3338, -659, -652, 138, 2035, -281, 860, 285, -33, -30, -511
        x"FF53",  -- 225        -705, -1609, -1067, -173, 886, -3338, -659, -652, 138, 2035, -281, 860, 285, -33, -30, -511
        x"0376",  -- 226        -705, -1609, -1067, -173, 886, -3338, -659, -652, 138, 2035, -281, 860, 285, -33, -30, -511
        x"F2F6",  -- 227        -705, -1609, -1067, -173, 886, -3338, -659, -652, 138, 2035, -281, 860, 285, -33, -30, -511
        x"FD6D",  -- 228        -705, -1609, -1067, -173, 886, -3338, -659, -652, 138, 2035, -281, 860, 285, -33, -30, -511
        x"FD74",  -- 229        -705, -1609, -1067, -173, 886, -3338, -659, -652, 138, 2035, -281, 860, 285, -33, -30, -511
        x"008A",  -- 230        -705, -1609, -1067, -173, 886, -3338, -659, -652, 138, 2035, -281, 860, 285, -33, -30, -511
        x"07F3",  -- 231        -705, -1609, -1067, -173, 886, -3338, -659, -652, 138, 2035, -281, 860, 285, -33, -30, -511
        x"FEE7",  -- 232        -705, -1609, -1067, -173, 886, -3338, -659, -652, 138, 2035, -281, 860, 285, -33, -30, -511
        x"035C",  -- 233        -705, -1609, -1067, -173, 886, -3338, -659, -652, 138, 2035, -281, 860, 285, -33, -30, -511
        x"011D",  -- 234        -705, -1609, -1067, -173, 886, -3338, -659, -652, 138, 2035, -281, 860, 285, -33, -30, -511
        x"FFDF",  -- 235        -705, -1609, -1067, -173, 886, -3338, -659, -652, 138, 2035, -281, 860, 285, -33, -30, -511
        x"FFE2",  -- 236        -705, -1609, -1067, -173, 886, -3338, -659, -652, 138, 2035, -281, 860, 285, -33, -30, -511
        x"FE01",  -- 237        -705, -1609, -1067, -173, 886, -3338, -659, -652, 138, 2035, -281, 860, 285, -33, -30, -511
        x"0108",  -- 238        264, -2389, -2571, -43, 1737, -3186, -1371, -1598, 418, 1238, -1558, 1270, 1223, -665, -529, -1418
        x"F6AB",  -- 239        264, -2389, -2571, -43, 1737, -3186, -1371, -1598, 418, 1238, -1558, 1270, 1223, -665, -529, -1418
        x"F5F5",  -- 240        264, -2389, -2571, -43, 1737, -3186, -1371, -1598, 418, 1238, -1558, 1270, 1223, -665, -529, -1418
        x"FFD5",  -- 241        264, -2389, -2571, -43, 1737, -3186, -1371, -1598, 418, 1238, -1558, 1270, 1223, -665, -529, -1418
        x"06C9",  -- 242        264, -2389, -2571, -43, 1737, -3186, -1371, -1598, 418, 1238, -1558, 1270, 1223, -665, -529, -1418
        x"F38E",  -- 243        264, -2389, -2571, -43, 1737, -3186, -1371, -1598, 418, 1238, -1558, 1270, 1223, -665, -529, -1418
        x"FAA5",  -- 244        264, -2389, -2571, -43, 1737, -3186, -1371, -1598, 418, 1238, -1558, 1270, 1223, -665, -529, -1418
        x"F9C2",  -- 245        264, -2389, -2571, -43, 1737, -3186, -1371, -1598, 418, 1238, -1558, 1270, 1223, -665, -529, -1418
        x"01A2",  -- 246        264, -2389, -2571, -43, 1737, -3186, -1371, -1598, 418, 1238, -1558, 1270, 1223, -665, -529, -1418
        x"04D6",  -- 247        264, -2389, -2571, -43, 1737, -3186, -1371, -1598, 418, 1238, -1558, 1270, 1223, -665, -529, -1418
        x"F9EA",  -- 248        264, -2389, -2571, -43, 1737, -3186, -1371, -1598, 418, 1238, -1558, 1270, 1223, -665, -529, -1418
        x"04F6",  -- 249        264, -2389, -2571, -43, 1737, -3186, -1371, -1598, 418, 1238, -1558, 1270, 1223, -665, -529, -1418
        x"04C7",  -- 250        264, -2389, -2571, -43, 1737, -3186, -1371, -1598, 418, 1238, -1558, 1270, 1223, -665, -529, -1418
        x"FD67",  -- 251        264, -2389, -2571, -43, 1737, -3186, -1371, -1598, 418, 1238, -1558, 1270, 1223, -665, -529, -1418
        x"FDEF",  -- 252        264, -2389, -2571, -43, 1737, -3186, -1371, -1598, 418, 1238, -1558, 1270, 1223, -665, -529, -1418
        x"FA76",  -- 253        264, -2389, -2571, -43, 1737, -3186, -1371, -1598, 418, 1238, -1558, 1270, 1223, -665, -529, -1418
        x"027B",  -- 254        635, 401, -2577, 1528, 1965, -1179, -934, -2113, 264, -2389, -2571, -43, 1737, -3186, -1371, -1598
        x"0191",  -- 255        635, 401, -2577, 1528, 1965, -1179, -934, -2113, 264, -2389, -2571, -43, 1737, -3186, -1371, -1598
        x"F5EF",  -- 256        635, 401, -2577, 1528, 1965, -1179, -934, -2113, 264, -2389, -2571, -43, 1737, -3186, -1371, -1598
        x"05F8",  -- 257        635, 401, -2577, 1528, 1965, -1179, -934, -2113, 264, -2389, -2571, -43, 1737, -3186, -1371, -1598
        x"07AD",  -- 258        635, 401, -2577, 1528, 1965, -1179, -934, -2113, 264, -2389, -2571, -43, 1737, -3186, -1371, -1598
        x"FB65",  -- 259        635, 401, -2577, 1528, 1965, -1179, -934, -2113, 264, -2389, -2571, -43, 1737, -3186, -1371, -1598
        x"FC5A",  -- 260        635, 401, -2577, 1528, 1965, -1179, -934, -2113, 264, -2389, -2571, -43, 1737, -3186, -1371, -1598
        x"F7BF",  -- 261        635, 401, -2577, 1528, 1965, -1179, -934, -2113, 264, -2389, -2571, -43, 1737, -3186, -1371, -1598
        x"0108",  -- 262        635, 401, -2577, 1528, 1965, -1179, -934, -2113, 264, -2389, -2571, -43, 1737, -3186, -1371, -1598
        x"F6AB",  -- 263        635, 401, -2577, 1528, 1965, -1179, -934, -2113, 264, -2389, -2571, -43, 1737, -3186, -1371, -1598
        x"F5F5",  -- 264        635, 401, -2577, 1528, 1965, -1179, -934, -2113, 264, -2389, -2571, -43, 1737, -3186, -1371, -1598
        x"FFD5",  -- 265        635, 401, -2577, 1528, 1965, -1179, -934, -2113, 264, -2389, -2571, -43, 1737, -3186, -1371, -1598
        x"06C9",  -- 266        635, 401, -2577, 1528, 1965, -1179, -934, -2113, 264, -2389, -2571, -43, 1737, -3186, -1371, -1598
        x"F38E",  -- 267        635, 401, -2577, 1528, 1965, -1179, -934, -2113, 264, -2389, -2571, -43, 1737, -3186, -1371, -1598
        x"FAA5",  -- 268        635, 401, -2577, 1528, 1965, -1179, -934, -2113, 264, -2389, -2571, -43, 1737, -3186, -1371, -1598
        x"F9C2",  -- 269        635, 401, -2577, 1528, 1965, -1179, -934, -2113, 264, -2389, -2571, -43, 1737, -3186, -1371, -1598
        x"009A",  -- 270        154, 2261, -312, 956, 317, -37, -34, -568, -705, -1609, -1067, -173, 886, -3338, -659, -652
        x"08D5",  -- 271        154, 2261, -312, 956, 317, -37, -34, -568, -705, -1609, -1067, -173, 886, -3338, -659, -652
        x"FEC8",  -- 272        154, 2261, -312, 956, 317, -37, -34, -568, -705, -1609, -1067, -173, 886, -3338, -659, -652
        x"03BC",  -- 273        154, 2261, -312, 956, 317, -37, -34, -568, -705, -1609, -1067, -173, 886, -3338, -659, -652
        x"013D",  -- 274        154, 2261, -312, 956, 317, -37, -34, -568, -705, -1609, -1067, -173, 886, -3338, -659, -652
        x"FFDB",  -- 275        154, 2261, -312, 956, 317, -37, -34, -568, -705, -1609, -1067, -173, 886, -3338, -659, -652
        x"FFDE",  -- 276        154, 2261, -312, 956, 317, -37, -34, -568, -705, -1609, -1067, -173, 886, -3338, -659, -652
        x"FDC8",  -- 277        154, 2261, -312, 956, 317, -37, -34, -568, -705, -1609, -1067, -173, 886, -3338, -659, -652
        x"FD3F",  -- 278        154, 2261, -312, 956, 317, -37, -34, -568, -705, -1609, -1067, -173, 886, -3338, -659, -652
        x"F9B7",  -- 279        154, 2261, -312, 956, 317, -37, -34, -568, -705, -1609, -1067, -173, 886, -3338, -659, -652
        x"FBD5",  -- 280        154, 2261, -312, 956, 317, -37, -34, -568, -705, -1609, -1067, -173, 886, -3338, -659, -652
        x"FF53",  -- 281        154, 2261, -312, 956, 317, -37, -34, -568, -705, -1609, -1067, -173, 886, -3338, -659, -652
        x"0376",  -- 282        154, 2261, -312, 956, 317, -37, -34, -568, -705, -1609, -1067, -173, 886, -3338, -659, -652
        x"F2F6",  -- 283        154, 2261, -312, 956, 317, -37, -34, -568, -705, -1609, -1067, -173, 886, -3338, -659, -652
        x"FD6D",  -- 284        154, 2261, -312, 956, 317, -37, -34, -568, -705, -1609, -1067, -173, 886, -3338, -659, -652
        x"FD74",  -- 285        154, 2261, -312, 956, 317, -37, -34, -568, -705, -1609, -1067, -173, 886, -3338, -659, -652
        x"F8E0",  -- 286        -1824, -1842, -1606, -452, -4190, -1751, -2040, -37, -1824, -1842, -1606, -452, -4190, -1751, -2040, -37
        x"F8CE",  -- 287        -1824, -1842, -1606, -452, -4190, -1751, -2040, -37, -1824, -1842, -1606, -452, -4190, -1751, -2040, -37
        x"F9BA",  -- 288        -1824, -1842, -1606, -452, -4190, -1751, -2040, -37, -1824, -1842, -1606, -452, -4190, -1751, -2040, -37
        x"FE3C",  -- 289        -1824, -1842, -1606, -452, -4190, -1751, -2040, -37, -1824, -1842, -1606, -452, -4190, -1751, -2040, -37
        x"EFA2",  -- 290        -1824, -1842, -1606, -452, -4190, -1751, -2040, -37, -1824, -1842, -1606, -452, -4190, -1751, -2040, -37
        x"F929",  -- 291        -1824, -1842, -1606, -452, -4190, -1751, -2040, -37, -1824, -1842, -1606, -452, -4190, -1751, -2040, -37
        x"F808",  -- 292        -1824, -1842, -1606, -452, -4190, -1751, -2040, -37, -1824, -1842, -1606, -452, -4190, -1751, -2040, -37
        x"FFDB",  -- 293        -1824, -1842, -1606, -452, -4190, -1751, -2040, -37, -1824, -1842, -1606, -452, -4190, -1751, -2040, -37
        x"F8E0",  -- 294        -1824, -1842, -1606, -452, -4190, -1751, -2040, -37, -1824, -1842, -1606, -452, -4190, -1751, -2040, -37
        x"F8CE",  -- 295        -1824, -1842, -1606, -452, -4190, -1751, -2040, -37, -1824, -1842, -1606, -452, -4190, -1751, -2040, -37
        x"F9BA",  -- 296        -1824, -1842, -1606, -452, -4190, -1751, -2040, -37, -1824, -1842, -1606, -452, -4190, -1751, -2040, -37
        x"FE3C",  -- 297        -1824, -1842, -1606, -452, -4190, -1751, -2040, -37, -1824, -1842, -1606, -452, -4190, -1751, -2040, -37
        x"EFA2",  -- 298        -1824, -1842, -1606, -452, -4190, -1751, -2040, -37, -1824, -1842, -1606, -452, -4190, -1751, -2040, -37
        x"F929",  -- 299        -1824, -1842, -1606, -452, -4190, -1751, -2040, -37, -1824, -1842, -1606, -452, -4190, -1751, -2040, -37
        x"F808",  -- 300        -1824, -1842, -1606, -452, -4190, -1751, -2040, -37, -1824, -1842, -1606, -452, -4190, -1751, -2040, -37
        x"FFDB",  -- 301        -1824, -1842, -1606, -452, -4190, -1751, -2040, -37, -1824, -1842, -1606, -452, -4190, -1751, -2040, -37
        x"0159",  -- 302        345, 748, 583, 361, -349, 1849, 133, 413, -69, -1115, 1106, 183, -231, 98, -456, 1789
        x"02EC",  -- 303        345, 748, 583, 361, -349, 1849, 133, 413, -69, -1115, 1106, 183, -231, 98, -456, 1789
        x"0247",  -- 304        345, 748, 583, 361, -349, 1849, 133, 413, -69, -1115, 1106, 183, -231, 98, -456, 1789
        x"0169",  -- 305        345, 748, 583, 361, -349, 1849, 133, 413, -69, -1115, 1106, 183, -231, 98, -456, 1789
        x"FEA3",  -- 306        345, 748, 583, 361, -349, 1849, 133, 413, -69, -1115, 1106, 183, -231, 98, -456, 1789
        x"0739",  -- 307        345, 748, 583, 361, -349, 1849, 133, 413, -69, -1115, 1106, 183, -231, 98, -456, 1789
        x"0085",  -- 308        345, 748, 583, 361, -349, 1849, 133, 413, -69, -1115, 1106, 183, -231, 98, -456, 1789
        x"019D",  -- 309        345, 748, 583, 361, -349, 1849, 133, 413, -69, -1115, 1106, 183, -231, 98, -456, 1789
        x"FFBB",  -- 310        345, 748, 583, 361, -349, 1849, 133, 413, -69, -1115, 1106, 183, -231, 98, -456, 1789
        x"FBA5",  -- 311        345, 748, 583, 361, -349, 1849, 133, 413, -69, -1115, 1106, 183, -231, 98, -456, 1789
        x"0452",  -- 312        345, 748, 583, 361, -349, 1849, 133, 413, -69, -1115, 1106, 183, -231, 98, -456, 1789
        x"00B7",  -- 313        345, 748, 583, 361, -349, 1849, 133, 413, -69, -1115, 1106, 183, -231, 98, -456, 1789
        x"FF19",  -- 314        345, 748, 583, 361, -349, 1849, 133, 413, -69, -1115, 1106, 183, -231, 98, -456, 1789
        x"0062",  -- 315        345, 748, 583, 361, -349, 1849, 133, 413, -69, -1115, 1106, 183, -231, 98, -456, 1789
        x"FE38",  -- 316        345, 748, 583, 361, -349, 1849, 133, 413, -69, -1115, 1106, 183, -231, 98, -456, 1789
        x"06FD",  -- 317        345, 748, 583, 361, -349, 1849, 133, 413, -69, -1115, 1106, 183, -231, 98, -456, 1789
        x"FE22",  -- 318        -478, 1618, 2006, 1646, -1051, 2157, -187, 2309, -401, -2171, 2333, 856, -981, 802, -792, 3337
        x"0652",  -- 319        -478, 1618, 2006, 1646, -1051, 2157, -187, 2309, -401, -2171, 2333, 856, -981, 802, -792, 3337
        x"07D6",  -- 320        -478, 1618, 2006, 1646, -1051, 2157, -187, 2309, -401, -2171, 2333, 856, -981, 802, -792, 3337
        x"066E",  -- 321        -478, 1618, 2006, 1646, -1051, 2157, -187, 2309, -401, -2171, 2333, 856, -981, 802, -792, 3337
        x"FBE5",  -- 322        -478, 1618, 2006, 1646, -1051, 2157, -187, 2309, -401, -2171, 2333, 856, -981, 802, -792, 3337
        x"086D",  -- 323        -478, 1618, 2006, 1646, -1051, 2157, -187, 2309, -401, -2171, 2333, 856, -981, 802, -792, 3337
        x"FF45",  -- 324        -478, 1618, 2006, 1646, -1051, 2157, -187, 2309, -401, -2171, 2333, 856, -981, 802, -792, 3337
        x"0905",  -- 325        -478, 1618, 2006, 1646, -1051, 2157, -187, 2309, -401, -2171, 2333, 856, -981, 802, -792, 3337
        x"FE6F",  -- 326        -478, 1618, 2006, 1646, -1051, 2157, -187, 2309, -401, -2171, 2333, 856, -981, 802, -792, 3337
        x"F785",  -- 327        -478, 1618, 2006, 1646, -1051, 2157, -187, 2309, -401, -2171, 2333, 856, -981, 802, -792, 3337
        x"091D",  -- 328        -478, 1618, 2006, 1646, -1051, 2157, -187, 2309, -401, -2171, 2333, 856, -981, 802, -792, 3337
        x"0358",  -- 329        -478, 1618, 2006, 1646, -1051, 2157, -187, 2309, -401, -2171, 2333, 856, -981, 802, -792, 3337
        x"FC2B",  -- 330        -478, 1618, 2006, 1646, -1051, 2157, -187, 2309, -401, -2171, 2333, 856, -981, 802, -792, 3337
        x"0322",  -- 331        -478, 1618, 2006, 1646, -1051, 2157, -187, 2309, -401, -2171, 2333, 856, -981, 802, -792, 3337
        x"FCE8",  -- 332        -478, 1618, 2006, 1646, -1051, 2157, -187, 2309, -401, -2171, 2333, 856, -981, 802, -792, 3337
        x"0D09",  -- 333        -478, 1618, 2006, 1646, -1051, 2157, -187, 2309, -401, -2171, 2333, 856, -981, 802, -792, 3337
        x"FD65",  -- 334        -667, -2933, 3236, 1390, -1574, 1370, -1026, 4441, -478, 1618, 2006, 1646, -1051, 2157, -187, 2309
        x"F48B",  -- 335        -667, -2933, 3236, 1390, -1574, 1370, -1026, 4441, -478, 1618, 2006, 1646, -1051, 2157, -187, 2309
        x"0CA4",  -- 336        -667, -2933, 3236, 1390, -1574, 1370, -1026, 4441, -478, 1618, 2006, 1646, -1051, 2157, -187, 2309
        x"056E",  -- 337        -667, -2933, 3236, 1390, -1574, 1370, -1026, 4441, -478, 1618, 2006, 1646, -1051, 2157, -187, 2309
        x"F9DA",  -- 338        -667, -2933, 3236, 1390, -1574, 1370, -1026, 4441, -478, 1618, 2006, 1646, -1051, 2157, -187, 2309
        x"055A",  -- 339        -667, -2933, 3236, 1390, -1574, 1370, -1026, 4441, -478, 1618, 2006, 1646, -1051, 2157, -187, 2309
        x"FBFE",  -- 340        -667, -2933, 3236, 1390, -1574, 1370, -1026, 4441, -478, 1618, 2006, 1646, -1051, 2157, -187, 2309
        x"1159",  -- 341        -667, -2933, 3236, 1390, -1574, 1370, -1026, 4441, -478, 1618, 2006, 1646, -1051, 2157, -187, 2309
        x"FE22",  -- 342        -667, -2933, 3236, 1390, -1574, 1370, -1026, 4441, -478, 1618, 2006, 1646, -1051, 2157, -187, 2309
        x"0652",  -- 343        -667, -2933, 3236, 1390, -1574, 1370, -1026, 4441, -478, 1618, 2006, 1646, -1051, 2157, -187, 2309
        x"07D6",  -- 344        -667, -2933, 3236, 1390, -1574, 1370, -1026, 4441, -478, 1618, 2006, 1646, -1051, 2157, -187, 2309
        x"066E",  -- 345        -667, -2933, 3236, 1390, -1574, 1370, -1026, 4441, -478, 1618, 2006, 1646, -1051, 2157, -187, 2309
        x"FBE5",  -- 346        -667, -2933, 3236, 1390, -1574, 1370, -1026, 4441, -478, 1618, 2006, 1646, -1051, 2157, -187, 2309
        x"086D",  -- 347        -667, -2933, 3236, 1390, -1574, 1370, -1026, 4441, -478, 1618, 2006, 1646, -1051, 2157, -187, 2309
        x"FF45",  -- 348        -667, -2933, 3236, 1390, -1574, 1370, -1026, 4441, -478, 1618, 2006, 1646, -1051, 2157, -187, 2309
        x"0905",  -- 349        -667, -2933, 3236, 1390, -1574, 1370, -1026, 4441, -478, 1618, 2006, 1646, -1051, 2157, -187, 2309
        x"FFB4",  -- 350        -76, -1239, 1229, 203, -256, 108, -507, 1987, 345, 748, 583, 361, -349, 1849, 133, 413
        x"FB29",  -- 351        -76, -1239, 1229, 203, -256, 108, -507, 1987, 345, 748, 583, 361, -349, 1849, 133, 413
        x"04CD",  -- 352        -76, -1239, 1229, 203, -256, 108, -507, 1987, 345, 748, 583, 361, -349, 1849, 133, 413
        x"00CB",  -- 353        -76, -1239, 1229, 203, -256, 108, -507, 1987, 345, 748, 583, 361, -349, 1849, 133, 413
        x"FF00",  -- 354        -76, -1239, 1229, 203, -256, 108, -507, 1987, 345, 748, 583, 361, -349, 1849, 133, 413
        x"006C",  -- 355        -76, -1239, 1229, 203, -256, 108, -507, 1987, 345, 748, 583, 361, -349, 1849, 133, 413
        x"FE05",  -- 356        -76, -1239, 1229, 203, -256, 108, -507, 1987, 345, 748, 583, 361, -349, 1849, 133, 413
        x"07C3",  -- 357        -76, -1239, 1229, 203, -256, 108, -507, 1987, 345, 748, 583, 361, -349, 1849, 133, 413
        x"0159",  -- 358        -76, -1239, 1229, 203, -256, 108, -507, 1987, 345, 748, 583, 361, -349, 1849, 133, 413
        x"02EC",  -- 359        -76, -1239, 1229, 203, -256, 108, -507, 1987, 345, 748, 583, 361, -349, 1849, 133, 413
        x"0247",  -- 360        -76, -1239, 1229, 203, -256, 108, -507, 1987, 345, 748, 583, 361, -349, 1849, 133, 413
        x"0169",  -- 361        -76, -1239, 1229, 203, -256, 108, -507, 1987, 345, 748, 583, 361, -349, 1849, 133, 413
        x"FEA3",  -- 362        -76, -1239, 1229, 203, -256, 108, -507, 1987, 345, 748, 583, 361, -349, 1849, 133, 413
        x"0739",  -- 363        -76, -1239, 1229, 203, -256, 108, -507, 1987, 345, 748, 583, 361, -349, 1849, 133, 413
        x"0085",  -- 364        -76, -1239, 1229, 203, -256, 108, -507, 1987, 345, 748, 583, 361, -349, 1849, 133, 413
        x"019D",  -- 365        -76, -1239, 1229, 203, -256, 108, -507, 1987, 345, 748, 583, 361, -349, 1849, 133, 413
        x"1191",  -- 366        4497, 4397, 4154, 4376, 2705, 4280, 4224, 108, 4497, 4397, 4154, 4376, 2705, 4280, 4224, 108
        x"112D",  -- 367        4497, 4397, 4154, 4376, 2705, 4280, 4224, 108, 4497, 4397, 4154, 4376, 2705, 4280, 4224, 108
        x"103A",  -- 368        4497, 4397, 4154, 4376, 2705, 4280, 4224, 108, 4497, 4397, 4154, 4376, 2705, 4280, 4224, 108
        x"1118",  -- 369        4497, 4397, 4154, 4376, 2705, 4280, 4224, 108, 4497, 4397, 4154, 4376, 2705, 4280, 4224, 108
        x"0A91",  -- 370        4497, 4397, 4154, 4376, 2705, 4280, 4224, 108, 4497, 4397, 4154, 4376, 2705, 4280, 4224, 108
        x"10B8",  -- 371        4497, 4397, 4154, 4376, 2705, 4280, 4224, 108, 4497, 4397, 4154, 4376, 2705, 4280, 4224, 108
        x"1080",  -- 372        4497, 4397, 4154, 4376, 2705, 4280, 4224, 108, 4497, 4397, 4154, 4376, 2705, 4280, 4224, 108
        x"006C",  -- 373        4497, 4397, 4154, 4376, 2705, 4280, 4224, 108, 4497, 4397, 4154, 4376, 2705, 4280, 4224, 108
        x"1191",  -- 374        4497, 4397, 4154, 4376, 2705, 4280, 4224, 108, 4497, 4397, 4154, 4376, 2705, 4280, 4224, 108
        x"112D",  -- 375        4497, 4397, 4154, 4376, 2705, 4280, 4224, 108, 4497, 4397, 4154, 4376, 2705, 4280, 4224, 108
        x"103A",  -- 376        4497, 4397, 4154, 4376, 2705, 4280, 4224, 108, 4497, 4397, 4154, 4376, 2705, 4280, 4224, 108
        x"1118",  -- 377        4497, 4397, 4154, 4376, 2705, 4280, 4224, 108, 4497, 4397, 4154, 4376, 2705, 4280, 4224, 108
        x"0A91",  -- 378        4497, 4397, 4154, 4376, 2705, 4280, 4224, 108, 4497, 4397, 4154, 4376, 2705, 4280, 4224, 108
        x"10B8",  -- 379        4497, 4397, 4154, 4376, 2705, 4280, 4224, 108, 4497, 4397, 4154, 4376, 2705, 4280, 4224, 108
        x"1080",  -- 380        4497, 4397, 4154, 4376, 2705, 4280, 4224, 108, 4497, 4397, 4154, 4376, 2705, 4280, 4224, 108
        x"006C",  -- 381        4497, 4397, 4154, 4376, 2705, 4280, 4224, 108, 4497, 4397, 4154, 4376, 2705, 4280, 4224, 108
        x"817F",  -- 382 tabs   st   rzp                 ; 32768 / (n - 1)
        x"0000",  -- 383 rzp    ld   0
        x"802E",  -- 384        st   rz
        x"0007",  -- 385        ld   h+3                 ; the set of colours, 8 further on for the rubbing
        x"4059",  -- 386        mul  c16
        x"120D",  -- 387        add  <rub
        x"108D",  -- 388        add  acol
        x"802F",  -- 389        st   cset
        x"002B",  -- 390        ld   ink
        x"406D",  -- 391        mul  c3686
        x"8050",  -- 392        st   t
        x"0070",  -- 393        ld   c4710
        x"3050",  -- 394        sub  t
        x"8030",  -- 395        st   tq
        x"1030",  -- 396        add  tq
        x"8030",  -- 397        st   tq                  ; the far ranges are this much lighter (x 2)
        x"0066",  -- 398        ld   c1014
        x"3050",  -- 399        sub  t
        x"E192",  -- 400        jp   ta1
        x"0052",  -- 401        ld   zero
        x"8031",  -- 402 ta1    st   tb                  ; the near ones this much
        x"0084",  -- 403        ld   c7fff
        x"302B",  -- 404        sub  ink
        x"4072",  -- 405        mul  c11904
        x"8032",  -- 406        st   ts                  ; and the foot of a range, under the next ridge, this much more
        x"002B",  -- 407        ld   ink                 ; (1 - .246 ink) ^ 16: how fast the ink runs out down the slope
        x"4073",  -- 408        mul  c16122
        x"8050",  -- 409        st   t
        x"0084",  -- 410        ld   c7fff
        x"3050",  -- 411        sub  t
        x"8050",  -- 412        st   t
        x"1050",  -- 413        add  t
        x"4050",  -- 414        mul  t
        x"8050",  -- 415        st   t
        x"1050",  -- 416        add  t
        x"4050",  -- 417        mul  t
        x"8050",  -- 418        st   t
        x"1050",  -- 419        add  t
        x"4050",  -- 420        mul  t
        x"8050",  -- 421        st   t
        x"1050",  -- 422        add  t
        x"4050",  -- 423        mul  t
        x"8033",  -- 424        st   g16
        x"002D",  -- 425        ld   dry
        x"4078",  -- 426        mul  c26624
        x"1068",  -- 427        add  c2048
        x"8034",  -- 428        st   brs                 ; how much the streaks differ
        x"0036",  -- 429 work   ld   tk
        x"402E",  -- 430        mul  rz
        x"306F",  -- 431        sub  c4096
        x"D1B2",  -- 432        jn   wk1
        x"0052",  -- 433        ld   zero
        x"106F",  -- 434 wk1    add  c4096
        x"8037",  -- 435        st   z
        x"0035",  -- 436        ld   un
        x"3055",  -- 437        sub  c8
        x"E228",  -- 438        jp   brush
        x"002F",  -- 439        ld   cset
        x"803B",  -- 440        st   cad
        x"0037",  -- 441        ld   z
        x"3053",  -- 442        sub  one
        x"E1C0",  -- 443        jp   po1
        x"006B",  -- 444        ld   c3277
        x"8037",  -- 445        st   z
        x"005E",  -- 446        ld   c64
        x"C1C1",  -- 447        jmp  po2
        x"0052",  -- 448 po1    ld   zero
        x"803C",  -- 449 po2    st   pof
        x"0037",  -- 450        ld   z
        x"1037",  -- 451        add  z
        x"8050",  -- 452        st   t
        x"1050",  -- 453        add  t
        x"8050",  -- 454        st   t
        x"1050",  -- 455        add  t
        x"8038",  -- 456        st   z8
        x"1050",  -- 457        add  t
        x"8039",  -- 458        st   z12
        x"0036",  -- 459        ld   tk
        x"803A",  -- 460        st   wad
        x"003A",  -- 461 chan   ld   wad                 ; light, then Cb, then Cr
        x"8248",  -- 462        st   >wa
        x"1067",  -- 463        add  c1024
        x"803A",  -- 464        st   wad
        x"003B",  -- 465        ld   cad
        x"103C",  -- 466        add  pof
        x"81DD",  -- 467        st   pa1
        x"003B",  -- 468        ld   cad
        x"1059",  -- 469        add  c16
        x"81DF",  -- 470        st   pa2
        x"1059",  -- 471        add  c16
        x"81E1",  -- 472        st   pa3
        x"1059",  -- 473        add  c16
        x"81E3",  -- 474        st   pa4
        x"105B",  -- 475        add  c32
        x"803B",  -- 476        st   cad
        x"0000",  -- 477 pa1    ld   0
        x"803D",  -- 478        st   cp
        x"0000",  -- 479 pa2    ld   0
        x"803E",  -- 480        st   cw
        x"0000",  -- 481 pa3    ld   0
        x"803F",  -- 482        st   cf
        x"0000",  -- 483 pa4    ld   0
        x"8040",  -- 484        st   ck
        x"003F",  -- 485        ld   cf                  ; q = the wash at 0.4 of the ink: .35 paper + .65 (pale wash .. far ink)
        x"303E",  -- 486        sub  cw
        x"8050",  -- 487        st   t
        x"0039",  -- 488        ld   z12
        x"4050",  -- 489        mul  t
        x"103E",  -- 490        add  cw
        x"303D",  -- 491        sub  cp
        x"8050",  -- 492        st   t
        x"007E",  -- 493        ld   c65
        x"4050",  -- 494        mul  t
        x"8042",  -- 495        st   e2
        x"103D",  -- 496        add  cp
        x"8051",  -- 497        st   q
        x"0040",  -- 498        ld   ck                  ; full ink: far .. near
        x"303F",  -- 499        sub  cf
        x"8050",  -- 500        st   t
        x"1050",  -- 501        add  t
        x"8050",  -- 502        st   t
        x"0038",  -- 503        ld   z8
        x"4050",  -- 504        mul  t
        x"103F",  -- 505        add  cf
        x"3051",  -- 506        sub  q
        x"8050",  -- 507        st   t
        x"007F",  -- 508        ld   c667
        x"4050",  -- 509        mul  t
        x"8043",  -- 510        st   bs
        x"0051",  -- 511        ld   q
        x"3043",  -- 512        sub  bs
        x"8043",  -- 513        st   bs
        x"0080",  -- 514        ld   c597
        x"4050",  -- 515        mul  t
        x"1050",  -- 516        add  t
        x"8041",  -- 517        st   e
        x"0056",  -- 518        ld   ten
        x"8044",  -- 519        st   i
        x"0041",  -- 520 pl1    ld   e                   ; from full ink to q
        x"1043",  -- 521        add  bs
        x"105B",  -- 522        add  c32
        x"8244",  -- 523        st   >tab
        x"0081",  -- 524        ld   c917
        x"4041",  -- 525        mul  e
        x"8041",  -- 526        st   e
        x"0044",  -- 527        ld   i
        x"3053",  -- 528        sub  one
        x"8044",  -- 529        st   i
        x"E208",  -- 530        jp   pl1
        x"0082",  -- 531        ld   c923
        x"4042",  -- 532        mul  e2
        x"8041",  -- 533        st   e
        x"005C",  -- 534        ld   c52
        x"8044",  -- 535        st   i
        x"0041",  -- 536 pl2    ld   e                   ; from q to paper
        x"103D",  -- 537        add  cp
        x"105B",  -- 538        add  c32
        x"8244",  -- 539        st   >tab
        x"0081",  -- 540        ld   c917
        x"4041",  -- 541        mul  e
        x"8041",  -- 542        st   e
        x"0044",  -- 543        ld   i
        x"3053",  -- 544        sub  one
        x"8044",  -- 545        st   i
        x"E218",  -- 546        jp   pl2
        x"003A",  -- 547        ld   wad
        x"3036",  -- 548        sub  tk
        x"306A",  -- 549        sub  c3072
        x"D1CD",  -- 550        jn   chan
        x"C2B1",  -- 551        jmp  done
        x"0036",  -- 552 brush  ld   tk
        x"106A",  -- 553        add  c3072
        x"8248",  -- 554        st   >wa
        x"1067",  -- 555        add  c1024
        x"803A",  -- 556        st   wad
        x"006F",  -- 557        ld   c4096
        x"3037",  -- 558        sub  z
        x"8050",  -- 559        st   t
        x"1050",  -- 560        add  t
        x"8050",  -- 561        st   t
        x"1050",  -- 562        add  t
        x"8050",  -- 563        st   t
        x"1050",  -- 564        add  t
        x"4030",  -- 565        mul  tq
        x"1031",  -- 566        add  tb
        x"105B",  -- 567        add  c32
        x"8045",  -- 568        st   lev
        x"0032",  -- 569        ld   ts
        x"8046",  -- 570        st   s1
        x"0037",  -- 571        ld   z
        x"306E",  -- 572        sub  c3932               ; (nothing stands before the nearest range)
        x"D240",  -- 573        jn   tp0
        x"0052",  -- 574        ld   zero
        x"8046",  -- 575        st   s1
        x"0074",  -- 576 tp0    ld   cu0
        x"8047",  -- 577        st   u
        x"005D",  -- 578        ld   c63
        x"8044",  -- 579        st   i
        x"0047",  -- 580 tp1    ld   u                   ; s1 x (3 u^2 - 2 u^3)
        x"E248",  -- 581        jp   tp2
        x"0052",  -- 582        ld   zero
        x"C256",  -- 583        jmp  tp3
        x"1047",  -- 584 tp2    add  u
        x"4047",  -- 585        mul  u
        x"8050",  -- 586        st   t
        x"1050",  -- 587        add  t
        x"4047",  -- 588        mul  u
        x"8051",  -- 589        st   q
        x"0050",  -- 590        ld   t
        x"3051",  -- 591        sub  q
        x"1050",  -- 592        add  t
        x"3051",  -- 593        sub  q
        x"1050",  -- 594        add  t
        x"8050",  -- 595        st   t
        x"1050",  -- 596        add  t
        x"4046",  -- 597        mul  s1
        x"1045",  -- 598 tp3    add  lev
        x"8244",  -- 599        st   >tab
        x"0047",  -- 600        ld   u
        x"3065",  -- 601        sub  c788
        x"8047",  -- 602        st   u
        x"0044",  -- 603        ld   i
        x"3053",  -- 604        sub  one
        x"8044",  -- 605        st   i
        x"E244",  -- 606        jp   tp1
        x"003A",  -- 607        ld   wad
        x"8248",  -- 608        st   >wa
        x"1067",  -- 609        add  c1024
        x"803A",  -- 610        st   wad
        x"0037",  -- 611        ld   z
        x"1037",  -- 612        add  z
        x"8050",  -- 613        st   t
        x"1050",  -- 614        add  t
        x"8050",  -- 615        st   t
        x"1050",  -- 616        add  t
        x"8050",  -- 617        st   t
        x"4079",  -- 618        mul  c26967
        x"804A",  -- 619        st   s56
        x"0050",  -- 620        ld   t
        x"1050",  -- 621        add  t
        x"8048",  -- 622        st   w                   ; 16 z: where the row of columns starts
        x"007C",  -- 623        ld   c39552
        x"304A",  -- 624        sub  s56
        x"304A",  -- 625        sub  s56
        x"4033",  -- 626        mul  g16
        x"8050",  -- 627        st   t
        x"1050",  -- 628        add  t
        x"420C",  -- 629        mul  <lh
        x"8050",  -- 630        st   t
        x"1050",  -- 631        add  t
        x"8050",  -- 632        st   t
        x"0076",  -- 633        ld   c17039
        x"4050",  -- 634        mul  t
        x"1050",  -- 635        add  t
        x"8049",  -- 636        st   s126
        x"007B",  -- 637        ld   c36700
        x"4050",  -- 638        mul  t
        x"804A",  -- 639        st   s56
        x"005A",  -- 640        ld   c31
        x"8044",  -- 641        st   i
        x"0048",  -- 642 st1    ld   w
        x"4049",  -- 643        mul  s126
        x"104A",  -- 644        add  s56
        x"8244",  -- 645        st   >tab
        x"0048",  -- 646        ld   w
        x"107D",  -- 647        add  c40503
        x"8048",  -- 648        st   w
        x"0044",  -- 649        ld   i
        x"3053",  -- 650        sub  one
        x"8044",  -- 651        st   i
        x"E282",  -- 652        jp   st1
        x"003A",  -- 653        ld   wad
        x"8248",  -- 654        st   >wa
        x"0037",  -- 655        ld   z
        x"3053",  -- 656        sub  one
        x"E296",  -- 657        jp   br0
        x"0064",  -- 658        ld   c777
        x"804B",  -- 659        st   sv
        x"0069",  -- 660        ld   c3001
        x"804C",  -- 661        st   sc
        x"004B",  -- 662 br0    ld   sv
        x"804D",  -- 663        st   bv
        x"004C",  -- 664        ld   sc
        x"804E",  -- 665        st   bc
        x"005D",  -- 666        ld   c63
        x"8044",  -- 667        st   i
        x"0034",  -- 668 br1    ld   brs
        x"404D",  -- 669        mul  bv
        x"106C",  -- 670        add  c3584               ; (never under -56)
        x"E2A1",  -- 671        jp   br2
        x"0052",  -- 672        ld   zero
        x"306C",  -- 673 br2    sub  c3584
        x"8244",  -- 674        st   >tab
        x"004D",  -- 675        ld   bv
        x"104E",  -- 676        add  bc
        x"804D",  -- 677        st   bv
        x"004E",  -- 678        ld   bc
        x"1077",  -- 679        add  c25717
        x"804E",  -- 680        st   bc
        x"0044",  -- 681        ld   i
        x"3053",  -- 682        sub  one
        x"8044",  -- 683        st   i
        x"E29C",  -- 684        jp   br1
        x"004D",  -- 685        ld   bv
        x"804B",  -- 686        st   sv
        x"004E",  -- 687        ld   bc
        x"804C",  -- 688        st   sc
        x"0035",  -- 689 done   ld   un
        x"3058",  -- 690        sub  c15
        x"E2B5",  -- 691        jp   dn1
        x"1059",  -- 692        add  c16
        x"8035",  -- 693 dn1    st   un
        x"0036",  -- 694        ld   tk
        x"1071",  -- 695        add  c8192
        x"8036",  -- 696        st   tk
        x"C1AD",  -- 697        jmp  work
        x"0029",  -- 698 start  ld   fc
        x"120B",  -- 699        add  <ft
        x"8029",  -- 700        st   fc
        x"8284",  -- 701        st   >tm
        x"0054",  -- 702        ld   three
        x"804F",  -- 703 hold   st   xv
        x"8310",  -- 704        st   >x
        x"0E00",  -- 705        ld   <k1[x]
        x"3C04",  -- 706        sub  h[x]
        x"8050",  -- 707        st   t
        x"E2C7",  -- 708        jp   hold1
        x"0052",  -- 709        ld   zero
        x"3050",  -- 710        sub  t
        x"3060",  -- 711 hold1  sub  c128
        x"D2CB",  -- 712        jn   hold2
        x"0E00",  -- 713        ld   <k1[x]
        x"8C04",  -- 714        st   h[x]
        x"0E04",  -- 715 hold2  ld   <k5[x]
        x"3C08",  -- 716        sub  h5[x]
        x"8050",  -- 717        st   t
        x"E2D1",  -- 718        jp   hold3
        x"0052",  -- 719        ld   zero
        x"3050",  -- 720        sub  t
        x"3060",  -- 721 hold3  sub  c128
        x"D2D5",  -- 722        jn   hold4
        x"0E04",  -- 723        ld   <k5[x]
        x"8C08",  -- 724        st   h5[x]
        x"004F",  -- 725 hold4  ld   xv
        x"3053",  -- 726        sub  one
        x"E2BF",  -- 727        jp   hold
        x"0028",  -- 728        ld   ph
        x"501C",  -- 729        shr  14
        x"8310",  -- 730        st   >x                  ; bit 0: which bound, bit 1: in
        x"0208",  -- 731        ld   <n
        x"3209",  -- 732        sub  <en
        x"8050",  -- 733        st   t
        x"0028",  -- 734        ld   ph
        x"D2EA",  -- 735        jn   lin
        x"0050",  -- 736        ld   t
        x"D2FB",  -- 737        jn   lno
        x"0420",  -- 738        ld   tg[b]
        x"3C0C",  -- 739        sub  st[x]
        x"8420",  -- 740        st   tg[b]
        x"3068",  -- 741        sub  c2048
        x"E2F5",  -- 742        jp   lyes
        x"0068",  -- 743        ld   c2048
        x"8420",  -- 744        st   tg[b]
        x"C2FB",  -- 745        jmp  lno
        x"0050",  -- 746 lin    ld   t
        x"1208",  -- 747        add  <n
        x"E2FB",  -- 748        jp   lno
        x"0020",  -- 749        ld   tg
        x"1021",  -- 750        add  tg+1
        x"1C0C",  -- 751        add  st[x]
        x"307A",  -- 752        sub  cmax                ; never closer together than 0.21
        x"E2FB",  -- 753        jp   lno
        x"0420",  -- 754        ld   tg[b]
        x"1C0C",  -- 755        add  st[x]
        x"8420",  -- 756        st   tg[b]
        x"0C0C",  -- 757 lyes   ld   st[x]
        x"306F",  -- 758        sub  c4096
        x"E2FD",  -- 759        jp   lnext
        x"0C0C",  -- 760        ld   st[x]
        x"1C0C",  -- 761        add  st[x]
        x"C2FC",  -- 762        jmp  lset
        x"0063",  -- 763 lno    ld   c512
        x"8C0C",  -- 764 lset   st   st[x]
        x"0028",  -- 765 lnext  ld   ph                  ; the line for the next count
        x"1083",  -- 766        add  c4000
        x"8028",  -- 767        st   ph
        x"501C",  -- 768        shr  14
        x"8310",  -- 769        st   >x
        x"0028",  -- 770        ld   ph
        x"D306",  -- 771        jn   lin2
        x"0420",  -- 772        ld   tg[b]
        x"C308",  -- 773        jmp  lthr
        x"0420",  -- 774 lin2   ld   tg[b]
        x"1C0C",  -- 775        add  st[x]
        x"8308",  -- 776 lthr   st   >thr
        x"0020",  -- 777        ld   tg
        x"3022",  -- 778        sub  us
        x"5006",  -- 779        shr  3
        x"1022",  -- 780        add  us
        x"8022",  -- 781        st   us
        x"0021",  -- 782        ld   tg+1
        x"3023",  -- 783        sub  us+1
        x"5006",  -- 784        shr  3
        x"1023",  -- 785        add  us+1
        x"8023",  -- 786        st   us+1
        x"0084",  -- 787        ld   c7fff
        x"3022",  -- 788        sub  us
        x"3023",  -- 789        sub  us+1
        x"8050",  -- 790        st   t
        x"500A",  -- 791        shr  5
        x"1022",  -- 792        add  us
        x"8304",  -- 793        st   >low
        x"0050",  -- 794        ld   t
        x"5008",  -- 795        shr  4
        x"8024",  -- 796        st   r
        x"0050",  -- 797        ld   t
        x"3024",  -- 798        sub  r
        x"8024",  -- 799        st   r
        x"0008",  -- 800        ld   h5
        x"302A",  -- 801        sub  e5
        x"5004",  -- 802        shr  2
        x"102A",  -- 803        add  e5
        x"802A",  -- 804        st   e5
        x"020A",  -- 805        ld   <cls
        x"8310",  -- 806        st   >x
        x"002A",  -- 807        ld   e5
        x"102A",  -- 808        add  e5
        x"402A",  -- 809        mul  e5
        x"4C10",  -- 810        mul  sm1[x]
        x"1C14",  -- 811        add  sm0[x]
        x"8025",  -- 812        st   r+1
        x"306F",  -- 813        sub  c4096
        x"8290",  -- 814        st   >sh                 ; delay across: 16 (1/step - 1) pixels
        x"4C18",  -- 815        mul  xs[x]               ; the program's own ranges start that much further left (SD: 240 further right)
        x"8050",  -- 816        st   t
        x"0C1C",  -- 817        ld   xb[x]
        x"3050",  -- 818        sub  t
        x"8242",  -- 819        st   >x0
        x"0053",  -- 820        ld   one
        x"804F",  -- 821 nw     st   xv
        x"8310",  -- 822        st   >x
        x"0426",  -- 823        ld   y[b]
        x"4424",  -- 824        mul  r[b]
        x"8050",  -- 825        st   t
        x"006F",  -- 826        ld   c4096
        x"3050",  -- 827        sub  t
        x"8050",  -- 828        st   t
        x"1050",  -- 829        add  t
        x"8050",  -- 830        st   t
        x"1050",  -- 831        add  t
        x"8050",  -- 832        st   t
        x"1050",  -- 833        add  t
        x"8050",  -- 834        st   t
        x"0426",  -- 835        ld   y[b]
        x"4050",  -- 836        mul  t
        x"8050",  -- 837        st   t
        x"1050",  -- 838        add  t
        x"8050",  -- 839        st   t
        x"1050",  -- 840        add  t
        x"8426",  -- 841        st   y[b]
        x"306F",  -- 842        sub  c4096
        x"E34E",  -- 843        jp   nw1
        x"006F",  -- 844        ld   c4096
        x"8426",  -- 845        st   y[b]
        x"004F",  -- 846 nw1    ld   xv
        x"3053",  -- 847        sub  one
        x"E335",  -- 848        jp   nw
        x"0027",  -- 849        ld   y+1
        x"1062",  -- 850        add  c256
        x"8301",  -- 851        st   >b
        x"0009",  -- 852        ld   h6                  ; camera strength; the gain is 0 with it
        x"8288",  -- 853        st   >cam
        x"3063",  -- 854        sub  c512
        x"D35A",  -- 855        jn   gain
        x"0026",  -- 856        ld   y
        x"C35B",  -- 857        jmp  gain1
        x"0052",  -- 858 gain   ld   zero
        x"8302",  -- 859 gain1  st   >g
        x"000B",  -- 860        ld   h5+3
        x"302B",  -- 861        sub  ink
        x"5004",  -- 862        shr  2
        x"102B",  -- 863        add  ink
        x"802B",  -- 864        st   ink
        x"0005",  -- 865        ld   h+1
        x"302C",  -- 866        sub  mst
        x"5004",  -- 867        shr  2
        x"102C",  -- 868        add  mst
        x"802C",  -- 869        st   mst
        x"0006",  -- 870        ld   h+2
        x"302D",  -- 871        sub  dry
        x"5004",  -- 872        shr  2
        x"102D",  -- 873        add  dry
        x"802D",  -- 874        st   dry
        x"405F",  -- 875        mul  c120
        x"8250",  -- 876        st   >dry                ; 0 .. 59
        x"002C",  -- 877        ld   mst
        x"4075",  -- 878        mul  cm602
        x"1061",  -- 879        add  c244
        x"8281",  -- 880        st   >mo
        x"0004",  -- 881        ld   h
        x"4057",  -- 882        mul  c14
        x"1053",  -- 883        add  one
        x"8282",  -- 884        st   >n                  ; ranges - 1: 1 .. 7
        x"1085",  -- 885        add  arz
        x"C17E",  -- 886        jmp  tabs
        others => x"0000"
        -- >>>
    );
    ---------------------------------------------------------------------------

    signal s_rs_q : std_logic_vector(15 downto 0) := (others => '0');
    signal s_pmq  : std_logic_vector(15 downto 0) := (others => '0');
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
    attribute no_rw_check of r_ws  : signal is true;
    attribute no_rw_check of r_is  : signal is true;
    attribute no_rw_check of r_tp  : signal is true;
    attribute no_rw_check of r_br  : signal is true;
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
    signal s_xe   : unsigned(10 downto 0) := to_unsigned(1990, 11);  -- s_x where the drawn line ends
    signal s_cvx  : unsigned(4 downto 0)  := to_unsigned(8, 5);      -- a cell's width and height in 1080-line pixels
    signal s_cvy  : unsigned(4 downto 0)  := to_unsigned(8, 5);
    signal s_lh   : unsigned(5 downto 0)  := to_unsigned(8, 6);      -- from one line of the field to the next, 1/8 of a 1080 line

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
    signal y_a    : unsigned(13 downto 0) := (others => '0');        -- how far down the line is, 1/8 of a 1080 line
    signal y_l    : unsigned(10 downto 0) := (others => '0');        -- the drawn line's, whole; held until the next line starts
    signal p_on   : std_logic := '0';                                -- a drawn pixel is at t(C_AV - 1)
    signal p_av   : std_logic_vector(C_LAT - 1 downto C_AV) := (others => '0');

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
    signal s_hv   : unsigned(11 downto 0);                           -- the program's own ranges
    signal s_wob  : signed(7 downto 0) := (others => '0');           -- a little roughness
    signal s_twd  : unsigned(11 downto 0) := (others => '0');
    signal s_twa  : unsigned(9 downto 0) := (others => '0');
    signal s_twe, s_cwe : std_logic := '0';

    -- Osc
    signal o_y0   : unsigned(9 downto 0);                            -- how far they have drifted, down and across
    signal o_dr   : unsigned(10 downto 0);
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
    signal c_pc   : unsigned(C_PMA - 1 downto 0) := (others => '0');
    signal c_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal c_ad, c_ra : unsigned(C_PMA - 1 downto 0);
    signal c_xr   : std_logic_vector(1 downto 0) := "00";
    signal c_in, c_m : std_logic_vector(15 downto 0) := (others => '0');
    signal c_a    : signed(16 downto 0) := (others => '0');
    signal c_q    : unsigned(15 downto 0) := (others => '0');
    signal c_cnt  : unsigned(5 downto 0) := (others => '0');
    signal c_we, c_ow, c_ex, c_mu : std_logic := '0';
    signal w_x, w_thr, w_low, w_g, w_b, w_sh, w_cam, w_tm, w_n, w_mo, w_dry, w_wa, w_tab, w_x0 : std_logic;

    -- what it hands out
    signal s_low  : unsigned(11 downto 0) := to_unsigned(512, 12);   -- the dark bound
    signal s_g    : unsigned(11 downto 0) := to_unsigned(364, 12);   -- gain x 256
    signal s_bc   : unsigned(5 downto 0) := to_unsigned(32, 6);      -- the step of the smoothing, x 64
    signal s_si   : unsigned(3 downto 0) := (others => '0');         -- its delay across: cells and pixels
    signal s_sf   : unsigned(2 downto 0) := (others => '0');
    signal s_nc   : unsigned(5 downto 0) := (others => '0');         -- 63 - camera strength
    signal s_tm   : unsigned(15 downto 0) := (others => '0');        -- time in sixtieths of a second
    signal s_nm   : unsigned(2 downto 0) := to_unsigned(5, 3);       -- how many tones, less one
    signal s_mo   : signed(8 downto 0) := to_signed(108, 9);         -- the mist starts above this
    signal s_dr   : unsigned(5 downto 0) := to_unsigned(29, 6);      -- how dry the brush is, 0 .. 59
    signal s_x0   : unsigned(10 downto 0) := (others => '0');        -- where its own ranges start
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0'); -- S7 .. S11
    signal s_flip : std_logic;                                       -- dark is near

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
    signal d_ng   : unsigned(12 downto 0) := (others => '0');
    signal d_ns   : signed(13 downto 0) := (others => '0');
    signal d_ex, d_ey : unsigned(2 downto 0) := (others => '0');
    signal d_m    : unsigned(5 downto 0) := (others => '0');
    signal d_ng2  : unsigned(12 downto 0) := (others => '0');
    signal d_g0   : unsigned(11 downto 0) := (others => '0');
    signal d_n1, d_n0, d_na : signed(7 downto 0) := (others => '0');
    signal d_rn   : unsigned(5 downto 0);
    signal d_k    : unsigned(16 downto 0) := (others => '0');        -- brightness x tones: tone (3 bits), place in it (14)
    signal d_k0   : unsigned(13 downto 0) := (others => '0');
    signal d_ks   : signed(14 downto 0) := (others => '0');
    signal d_bd   : unsigned(12 downto 0) := (others => '0');        -- how deep the tone's range is here, quarter pixels (10.3)
    signal d_bn, d_b0 : unsigned(9 downto 0) := (others => '0');
    signal d_bs   : signed(10 downto 0) := (others => '0');
    signal d_st   : unsigned(2 downto 0) := (others => '0');         -- how steep, 7 = most
    signal d_nl   : signed(10 downto 0) := (others => '0');
    signal d_nd   : signed(8 downto 0) := (others => '0');

    -- output
    signal s_ey   : unsigned(9 downto 0) := (others => '0');         -- light, 0 .. 1023
    signal s_eu, s_ev : signed(9 downto 0) := (others => '0');       -- colour, Cb and Cr
    signal s_oy0, s_oy1, s_oy2, s_oyf : unsigned(9 downto 0) := (others => '0');
    signal s_ou0, s_ou1, s_ou2, s_ouf : signed(9 downto 0) := (others => '0');
    signal s_ov0, s_ov1, s_ov2, s_ovf : signed(9 downto 0) := (others => '0');
    signal s_out  : t_video_stream_yuv444_30b;

    -- its own ranges ("hN" = N clocks after h_x)
    signal h_c, h_x : unsigned(10 downto 0) := (others => '0');      -- where the cell is drawn; the same on range i
    signal h_mi, h_tu : std_logic;                                   -- range mirrored; half a turn on
    signal h_ra   : unsigned(7 downto 0);
    signal s_rdq  : std_logic_vector(15 downto 0) := (others => '0');
    signal h1_f, h2_f : unsigned(2 downto 0) := (others => '0');
    signal h2_r, h3_r, h4_r : unsigned(7 downto 0) := (others => '0');
    signal h2_d   : signed(5 downto 0) := (others => '0');
    signal h3_p   : signed(8 downto 0) := (others => '0');
    signal h5_r   : unsigned(8 downto 0) := (others => '0');
    signal h5_b, h6_d, h7_w : signed(11 downto 0) := (others => '0');
    signal h_m    : unsigned(8 downto 0) := (others => '0');
    signal h_na   : unsigned(7 downto 0);
    signal s_ntq, h_nt : std_logic_vector(15 downto 0) := (others => '0');
    signal h_dy   : unsigned(6 downto 0);
    signal h_sun  : unsigned(7 downto 0) := (others => '0');         -- half the sun's width on this line

    -- the tile of roughness
    signal l_a    : unsigned(8 downto 0);
    signal s_tlq  : std_logic_vector(7 downto 0) := (others => '0');
    signal l_tl   : signed(7 downto 0) := (others => '0');           -- along the ridges' lines
    signal l_fi   : unsigned(2 downto 0) := (others => '0');         -- the paper's fibres

    -- mist
    signal m_y    : unsigned(9 downto 0) := (others => '0');
    signal m_st, m_go, m_on, m_cr, m_tw, m_yb : std_logic := '0';
    signal m_x    : unsigned(5 downto 0) := (others => '0');
    signal m_i    : unsigned(4 downto 0) := (others => '0');
    signal m_c    : unsigned(3 downto 0) := (others => '0');
    signal m_ra   : unsigned(9 downto 0);
    signal s_miq, m_r : std_logic_vector(3 downto 0) := (others => '0');
    signal m_s, m_a, m_b : unsigned(8 downto 0) := (others => '0');
    signal m_d    : signed(9 downto 0) := (others => '0');
    signal m_v    : unsigned(14 downto 0) := (others => '0');
    signal e5_mm  : unsigned(7 downto 0) := (others => '0');

    -- tables written by the processor
    signal t_wa   : unsigned(11 downto 0) := (others => '0');
    signal t_we   : std_logic_vector(5 downto 0);
    signal s_tpq, s_brq, s_pyq, s_puq, s_pvq : std_logic_vector(7 downto 0) := (others => '0');
    signal s_isq  : std_logic_vector(15 downto 0) := (others => '0');

    -- how far below its ridge every column is
    signal w0_k, w1_k, w2_k, w_qc : unsigned(2 downto 0) := (others => '0');
    signal w0_d, w1_d, w2_d, w_ac : unsigned(12 downto 0) := (others => '0');
    signal w_rc   : unsigned(7 downto 0) := (others => '0');
    signal w_h    : unsigned(4 downto 0);
    signal s_wsq  : std_logic_vector(15 downto 0) := (others => '0');
    signal w_ea, w_eb, w_ow, w_lt, w_ri, w_le, w_sel, w_we, w_up, w_a1, w_a2, w_rz, w_lz : std_logic := '0';
    signal w_dt   : unsigned(3 downto 0);
    signal w_ad   : unsigned(15 downto 0) := (others => '0');
    signal w_sm   : unsigned(17 downto 0) := (others => '0');

    -- the pixel's way
    signal s_two, s_tog : std_logic := '0';                          -- this pixel is two of 1080 lines wide
    signal e2_k, e3_k, e4_k, e5_k, e6_k, e7_k, e8_k, e9_k, e10_k, e11_k, e12_k, e13_k : unsigned(2 downto 0) := (others => '0');
    signal e2_j, e3_mw, e8_j : unsigned(2 downto 0) := (others => '0');
    signal e2_g, e3_g : unsigned(7 downto 0) := (others => '0');
    signal e4_g   : unsigned(5 downto 0) := (others => '0');
    signal e2_b, e3_b, e3_1, e4_0, e5_0 : unsigned(9 downto 0) := (others => '0');
    signal e2_l, e2_h : signed(14 downto 0) := (others => '0');
    signal e2_v, e3_v : signed(9 downto 0) := (others => '0');
    signal e3_ra, e3_rb : unsigned(10 downto 0) := (others => '0');
    signal e3_s, e4_d, e5_d, e6_d : unsigned(7 downto 0) := (others => '0');
    signal e3_ga, e3_gb, e3_h : std_logic := '0';
    signal e3_ok, e4_ok, e5_nk : std_logic := '0';
    signal e4_q   : unsigned(8 downto 0) := (others => '0');
    signal e4_e   : unsigned(3 downto 0) := (others => '0');
    signal e4_c, e5_c, e4_l, e5_l, e6_l : unsigned(7 downto 0) := (others => '0');
    signal e4_w   : signed(8 downto 0) := (others => '0');
    signal e5_w   : unsigned(5 downto 0) := (others => '0');
    signal e5_q, e6_q : unsigned(9 downto 0) := (others => '0');
    signal e5_z   : unsigned(4 downto 0) := (others => '0');
    signal e5_m, e6_m, e6_t, e7_s : unsigned(7 downto 0) := (others => '0');
    signal e6_x   : signed(8 downto 0) := (others => '0');
    signal e7_d   : unsigned(8 downto 0) := (others => '0');
    signal e7_m, e8_m : unsigned(6 downto 0) := (others => '0');
    signal g_1, g_2 : signed(7 downto 0) := (others => '0');
    signal e6_gp  : unsigned(4 downto 0) := (others => '0');
    signal e6_ed  : unsigned(2 downto 0) := (others => '0');
    signal e6_of, e7_of : std_logic := '0';
    signal e7_l   : unsigned(9 downto 0) := (others => '0');
    signal e8_a, e8_l, e9_a, e10_a : unsigned(7 downto 0) := (others => '0');

    -- streaks
    signal b7_p   : unsigned(1 downto 0) := "00";
    signal b7_c, b8_c, b8_y, b_a : unsigned(8 downto 0) := (others => '0');
    signal b_o    : unsigned(3 downto 0);
    signal b_s    : unsigned(4 downto 0);
    signal b8_v   : std_logic := '0';
    signal b_v    : std_logic_vector(5 downto 1) := (others => '0');
    signal b_0, b_1, b_0d, b_0e, b_g : signed(7 downto 0) := (others => '0');
    signal b_d    : signed(8 downto 0) := (others => '0');
    signal b_p    : signed(12 downto 0) := (others => '0');
    signal b_f1, b_f2 : unsigned(3 downto 0) := (others => '0');

    -- firs
    signal f2_h   : unsigned(5 downto 0) := (others => '0');
    signal f2_p, f3_p : unsigned(4 downto 0) := (others => '0');
    signal f3_h   : std_logic := '0';
    signal s_fiq, f4_r : std_logic_vector(15 downto 0) := (others => '0');
    signal f4_a, f4_b : unsigned(5 downto 0) := (others => '0');
    signal f5_a, f5_b, f6_a, f6_b : signed(5 downto 0) := (others => '0');
    signal f5_ha, f5_hb : unsigned(4 downto 0) := (others => '0');
    signal f6_na, f6_nb, f8_v, f9_v : std_logic := '0';
    signal f7_a, f7_b, f8_e : unsigned(3 downto 0) := (others => '1');
    signal f9_t   : unsigned(8 downto 0) := (others => '0');

    -- colour
    signal r_ls   : std_logic_vector(22 downto 0) := "10110011100011110000101";
    signal e_gr   : signed(4 downto 0) := (others => '0');
    signal e_x    : unsigned(10 downto 0) := (others => '0');        -- how far the pixel is right of the sun's middle, of 1080 lines
    signal e11_a  : signed(9 downto 0) := (others => '0');
    signal e12_i, e13_i : unsigned(5 downto 0) := (others => '0');
    signal e12_z, e12_s, e12_t, e12_g : std_logic := '0';            -- sky; in the seal; on its sign; on the sun
    signal l_r1, l_r2, l_r3, l_ro : std_logic := '0';
    signal e14_t, e15_t : unsigned(1 downto 0) := "00";
    signal e15_x  : unsigned(5 downto 0) := (others => '0');
    signal e15_y, e15_u, e15_v : std_logic_vector(7 downto 0) := (others => '0');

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
                    s_vc <= "11"; s_wm1 <= to_unsigned(719, 11);  s_xe <= to_unsigned(790, 11);  s_cvx <= to_unsigned(16, 5); s_cvy <= to_unsigned(18, 5);
                when 8 | 12 =>                                                 -- 576
                    s_vc <= "10"; s_wm1 <= to_unsigned(719, 11);  s_xe <= to_unsigned(790, 11);  s_cvx <= to_unsigned(16, 5); s_cvy <= to_unsigned(15, 5);
                when 5 | 6 | 14 =>                                             -- 720p
                    s_vc <= "01"; s_wm1 <= to_unsigned(1279, 11); s_xe <= to_unsigned(1350, 11); s_cvx <= to_unsigned(12, 5); s_cvy <= to_unsigned(12, 5);
                when others =>                                                 -- 1080
                    s_vc <= "00"; s_wm1 <= to_unsigned(1919, 11); s_xe <= to_unsigned(1990, 11); s_cvx <= to_unsigned(8, 5);  s_cvy <= to_unsigned(8, 5);
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 8 | 1 | 2 | 10 => s_il <= '1';
                when others             => s_il <= '0';
            end case;
            if s_il = '1' then
                s_lh <= s_cvy & '0';
            else
                s_lh <= '0' & s_cvy;
            end if;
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
            if s_fld = '1' then
                y_a <= (others => '0');
            elsif s_av(7) = '1' and s_av(6) = '0' then
                y_a <= y_a + s_lh;
            end if;
            if g_go = '1' then
                y_l <= y_a(13 downto 3);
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

            -- the drawn line: as long as the one that came in, 72 clocks later
            if s_x = C_AV - 7 then
                p_on <= '1';
            elsif s_x = s_xe then
                p_on <= '0';
            end if;
            p_av <= p_av(C_LAT - 2 downto C_AV) & p_on;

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
    o_dr <= s_tm(10 downto 0);
    o_y0 <= s_tm(11 downto 2);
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
    --   q = 3 (cell + 3)   own scene + camera strength (.. - own scene)            6  + roughness, clamp    7  into the ring
    -- Results are in x_r three clocks after the step. The first row / column starts at its own value. The two steps
    -- across are late by s_si cells and s_sf pixels: the ring's column is that much smaller, and the way out reads
    -- s_sf pixels further on; the line's last value goes on in until the last columns have come out.
    -- The ring's address is column + 3 (so 0 .. 2 can stand for "left of the picture").
    -- The program's own ranges come in s_hv at q = 3, the roughness in s_wob at q = 6, both for cell s_x(10 downto 3) - 3.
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
                v_r := signed(resize(x_r, 14)) + resize(s_wob, 14);
                if v_r(13) = '1' then
                    s_twd <= (others => '0');
                elsif v_r(12) = '1' then
                    s_twd <= (others => '1');
                else
                    s_twd <= unsigned(v_r(11 downto 0));
                end if;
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
    -- A number for one of the picture's tables waits until the drawn line is over.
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
    c_ra    <= c_ad when c_ph(1) = '1' else c_pc;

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
                when 9      => c_in <= "000000" & (not s_vc(1) and not s_vc(0)) & (not s_vc(1) and s_vc(0)) & s_vc(1) & "0000000";
                when 10     => c_in <= x"000" & "00" & s_vc;
                when 11     => c_in <= x"000" & "00" & s_slow & not s_slow;
                when 12     => c_in <= '0' & std_logic_vector(s_lh) & "000000000";
                when 13     => c_in <= x"00" & "0000" & s_sw(2) & "000";
                when others => c_in <= (others => '-');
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
                        c_ir <= s_pmq;
                        c_pc <= c_pc + 1;
                    when 2 =>
                        if (c_ir(15) and not c_ir(14) and c_ir(9) and c_ir(6) and c_ir(2) and (p_on or p_av(C_E))) = '0' then
                            c_ph <= "11";
                            c_we <= c_ir(15) and not c_ir(14) and not c_ir(9);
                            c_ow <= c_ir(15) and not c_ir(14) and c_ir(9);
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
    w_tm  <= c_ow and c_ir(7) and c_ir(2);
    w_n   <= c_ow and c_ir(7) and c_ir(1);
    w_mo  <= c_ow and c_ir(7) and c_ir(0);
    w_dry <= c_ow and c_ir(6) and c_ir(4);
    w_wa  <= c_ow and c_ir(6) and c_ir(3);
    w_tab <= c_ow and c_ir(6) and c_ir(2);
    w_x0  <= c_ow and c_ir(6) and c_ir(1);

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if w_x   = '1' then c_xr  <= std_logic_vector(c_a(1 downto 0)); end if;
            if w_low = '1' then s_low <= unsigned(c_a(14 downto 3)); end if;
            if w_g   = '1' then s_g   <= unsigned(c_a(15 downto 4)); end if;
            if w_b   = '1' then s_bc  <= unsigned(c_a(14 downto 9)); end if;
            if w_sh  = '1' then s_si  <= unsigned(c_a(14 downto 11)); s_sf <= unsigned(c_a(10 downto 8)); end if;
            if w_cam = '1' then s_nc  <= not unsigned(c_a(14 downto 9)); end if;
            if w_tm  = '1' then s_tm  <= unsigned(c_a(15 downto 0)); end if;
            if w_n   = '1' then s_nm  <= unsigned(c_a(2 downto 0)); end if;
            if w_mo  = '1' then s_mo  <= c_a(8 downto 0); end if;
            if w_dry = '1' then s_dr  <= unsigned(c_a(5 downto 0)); end if;
            if w_x0  = '1' then s_x0  <= unsigned(c_a(10 downto 0)); end if;
            if s_fld = '1' then
                s_sw <= registers_in(6)(4 downto 0);
            end if;
        end if;
    end process;

    s_flip <= not s_sw(0);

    ---------------------------------------------------------------------------
    -- The way out. d_u(10 downto 3) = the column being fetched + 3 (its place in the ring); f = d_u(2 downto 0).
    -- With c the column, i = clocks from its first address (f = i + 3):
    --   i 0 .. 3   the four rows above this line, A B C D (row - 4 .. row - 1; the top row stands for what is above it)
    --   4, 6       brightness B + (C - B) y          6, 8    slope down, (C - A) at B to (D - B) at C
    --   7 .. 11    slope of column c - 1, its size g = larger + half the smaller; how much of it points down
    --   12 .. 18   both doubled until g is 4096 or more; one over it; that doubled back as often
    --   36         the pixels between columns c - 2 and c - 1 start; eight steps
    -- Multiplier: loaded at f = 7 (brightness), 1 (slope), 6 (slope down x one over g), 0 (one over g -> a tone's depth), 5 (x tones).
    ---------------------------------------------------------------------------
    with to_integer(s_nm) select d_rn <=                                          -- quarter pixels of a tone: x 137 / tones, / 128
        to_unsigned(63, 6) when 0 | 1,
        to_unsigned(46, 6) when 2,
        to_unsigned(34, 6) when 3,
        to_unsigned(28, 6) when 4,
        to_unsigned(23, 6) when 5,
        to_unsigned(20, 6) when 6,
        to_unsigned(17, 6) when others;

    d_p <= shift_left(resize(d_ph, 21), 3) + d_pl;

    p_dis : process(clk)
        variable f    : unsigned(2 downto 0);
        variable v_u  : unsigned(11 downto 0);
        variable v_sl : unsigned(2 downto 0);
        variable v_mm : unsigned(6 downto 0);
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
                when 0      => d_a <= resize(f_s(d_g0), 14);
                               d_b <= f_s(d_rn);
                when 5      => d_a <= resize(f_s(d_t4), 14);
                               d_b <= f_s(unsigned'(resize(s_nm, 6) + 1));
                when others => d_a <= resize(d_ns(13 downto 1), 14);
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
            -- both doubled, up to six times, until the size fills its register
            if f = 7 then
                d_ng <= d_g;
                d_ns <= resize(d_gyh, 14);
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
            if s_vc(1) = '1' then
                v_mm := d_m & '0';
            elsif s_vc(0) = '1' then
                v_mm := resize(d_m, 7) + d_m(5 downto 1);
            else
                v_mm := resize(d_m, 7);
            end if;
            if f = 0 then
                d_ng2 <= resize(v_mm, 13);
            elsif d_ey /= 0 then
                d_ng2 <= shift_left(d_ng2, 1);
            end if;
            if f = 7 then
                d_ey <= d_ex;
            elsif d_ey /= 0 and f /= 0 then
                d_ey <= d_ey - 1;
            end if;
            if f = 0 then
                d_n1 <= d_p(18 downto 11);
            end if;
            if f = 2 then
                d_bn <= unsigned(d_p(16 downto 7));
                if d_p(17) = '1' then
                    d_bn <= (others => '1');
                end if;
            end if;

            -- eight steps from one column to the next
            if f = 7 then
                d_k  <= d_k0 & "000";
                d_ks <= f_s(unsigned(d_p(14 downto 1))) - f_s(d_k0);
                d_k0 <= unsigned(d_p(14 downto 1));
                d_bd <= d_b0 & "000";
                d_bs <= f_s(d_bn) - f_s(d_b0);
                d_b0 <= d_bn;
                d_st <= not d_g0(10 downto 8) and (2 downto 0 => not d_g0(11));
                d_g0 <= d_ng2(11 downto 0) or (11 downto 0 => d_ng2(12));
                d_nl <= d_na & "000";
                d_nd <= resize(d_n0, 9) - resize(d_na, 9);
                d_na <= d_n0;
                d_n0 <= d_n1;
            else
                d_k  <= unsigned(signed(d_k) + resize(d_ks, 17));
                d_bd <= unsigned(signed(d_bd) + resize(d_bs, 13));
                d_nl <= d_nl + resize(d_nd, 11);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Its own landscape for K6 = 0 %: ranges - 1 ridges, each nearer one lower, slower .. and one tone darker, sliding past each other.
    -- One range a clock: h_x at q = i + 5, its brightness h7_w seven clocks later; the nearest wins. h_m holds a cell's result at q = 3,
    -- when p_src takes it (cell s_x(10 downto 3) - 3).
    -- The table's words are {foot of range a, brightness of range a - 2}; its upper half is the sun's half width on two lines, read as the line starts.
    ---------------------------------------------------------------------------
    h_mi <= not s_x(0);
    h_tu <= s_x(1) xnor s_x(0);
    h_ra(7) <= h_x(10) xor h_mi xor h_tu;
    h_ra(6 downto 0) <= h_x(9 downto 3) xor (6 downto 0 => h_mi);
    h_dy <= y_l(7 downto 1) xor (6 downto 0 => not y_l(8));                      -- how far from the sun's middle, line 256
    h_na <= '1' & h_dy when s_x(10 downto 3) = 0 else "00" & s_nm & (s_x(2 downto 0) + 1);

    p_rrd : process(clk)
    begin
        if rising_edge(clk) then
            s_rdq <= r_rd(to_integer(h_ra));
        end if;
    end process;

    p_rnt : process(clk)
    begin
        if rising_edge(clk) then
            s_ntq <= r_nt(to_integer(h_na));
        end if;
    end process;

    p_own : process(clk)
        variable v_d : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            if s_x(10 downto 3) = 0 then
                h_c <= s_x0;
            elsif s_x(2 downto 0) = 3 then
                h_c <= h_c + s_cvx;
            end if;
            if s_x(2 downto 0) = 3 then
                h_x <= h_c;
            else
                h_x <= h_x + s_tm(13 downto 3);
            end if;
            h1_f <= h_x(2 downto 0) xor (2 downto 0 => h_mi);
            h2_f <= h1_f;
            h2_r <= unsigned(s_rdq(7 downto 0));
            h2_d <= signed(s_rdq(13 downto 8));
            h3_p <= f_mul(h2_d, h2_f);
            h3_r <= h2_r;
            h4_r <= unsigned(resize(signed(h3_r) + resize(h3_p(8 downto 3), 8), 8));
            h_nt <= s_ntq;
            h5_r <= resize(h4_r, 9) + h4_r(7 downto 1);
            h5_b <= signed(unsigned'('0' & unsigned(h_nt(15 downto 8)) & "000")) - signed(resize(y_l, 12));
            h6_d <= h5_b - signed(resize(h5_r, 12));
            v_d  := h6_d and (11 downto 0 => not h6_d(11));
            h7_w <= signed(resize(unsigned(h_nt(7 downto 0)) & '0', 12)) - v_d;
            if s_x(2 downto 0) = 3 then
                h_m <= to_unsigned(32, 9);
            elsif h7_w > signed(resize(h_m, 12)) then
                h_m <= unsigned(h7_w(8 downto 0));
            end if;
            if s_x(10 downto 3) = 0 and s_x(2 downto 0) = 4 then
                h_sun <= unsigned(h_nt(7 downto 0));
                if (y_l(0) xor not y_l(8)) = '1' then
                    h_sun <= unsigned(h_nt(15 downto 8));
                end if;
                if s_sw(3) = '0' or y_l(10 downto 9) /= "00" then
                    h_sun <= (others => '0');
                end if;
            end if;
        end if;
    end process;

    s_hv <= h_m & "000";

    ---------------------------------------------------------------------------
    -- One tile of soft roughness, three readers in turn: the cells' brightness (q even), the width of the ridges' lines (q = 1, 5),
    -- the paper's fibres (q = 3, 7)
    ---------------------------------------------------------------------------
    with s_x(1 downto 0) select l_a <=
        y_l(6 downto 3) & e_x(7 downto 3)                                                            when "01",
        y_l(2) & y_l(3) & y_l(4) & y_l(5) & (e_x(10 downto 6) xor y_l(6 downto 2))                   when "11",
        r_row(3 downto 0) & s_x(7 downto 3)                                                          when others;

    p_rtl : process(clk)
    begin
        if rising_edge(clk) then
            s_tlq <= r_tl(to_integer(l_a));
        end if;
    end process;

    p_tile : process(clk)
    begin
        if rising_edge(clk) then
            if s_x(0) = '1' then
                s_wob <= signed(s_tlq);
            end if;
            if s_x(1 downto 0) = "10" then
                l_tl <= signed(s_tlq);
            end if;
            if s_x(1 downto 0) = "00" then
                l_fi <= unsigned(not s_tlq(7) & s_tlq(6 downto 5));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Mist: 32 x 32 points of 4 bits, 64 x 32 pixels apart, drifting. A point between two rows: five reads, most significant bit of the way
    -- down first, each bit picks the upper or the lower row: sum of 2^b x (row picked by bit b) = 0 .. 465. m_a and m_b are the
    -- values where the next piece of 64 pixels starts and ends; the first two are made in blanking.
    ---------------------------------------------------------------------------
    with to_integer(m_c(2 downto 0)) select m_yb <=
        m_y(4) when 1, m_y(3) when 2, m_y(2) when 3, m_y(1) when 4, m_y(0) when others;
    m_ra <= (m_y(9 downto 5) + unsigned'("" & m_yb)) & m_i;

    p_rmi : process(clk)
    begin
        if rising_edge(clk) then
            s_miq <= r_mi(to_integer(m_ra));
        end if;
    end process;

    p_mist : process(clk)
        variable v_x : unsigned(6 downto 0);
        variable v_d : signed(10 downto 0);
        variable v_m : signed(9 downto 0);
    begin
        if rising_edge(clk) then
            m_y  <= y_a(12 downto 3) + s_tm(12 downto 3);
            m_go <= w_tm;                                                         -- (the time has changed: before the first line)
            m_st <= m_go or (p_av(84) and not p_av(83));                          -- the drawn line has ended
            if g_go = '1' then
                m_on <= '1';
            elsif m_st = '1' then
                m_on <= '0';
            end if;
            v_x := resize(m_x, 7) + unsigned'(s_two & not s_two);
            if m_on = '0' then
                m_x  <= s_tm(7 downto 2);
                m_cr <= '0';
            else
                m_x  <= v_x(5 downto 0);
                m_cr <= v_x(6);
            end if;

            m_r <= s_miq;
            if m_c = 3 then
                m_s <= resize(unsigned(m_r), 9);
            else
                m_s <= (m_s(7 downto 0) & '0') + unsigned(m_r);
            end if;
            if m_c /= 0 then
                m_c <= m_c + 1;
            end if;
            if m_c = 8 then
                m_a  <= m_b;
                m_b  <= m_s;
                m_i  <= m_i + 1;
                m_tw <= '0';
                m_c  <= "000" & m_tw;
            end if;
            if m_st = '1' then
                m_i  <= s_tm(12 downto 8);
                m_tw <= '1';
            end if;
            if m_st = '1' or m_cr = '1' then
                m_c <= x"1";
            end if;

            v_d := resize(m_d, 11);
            if s_two = '1' then
                v_d := m_d & '0';
            end if;
            if m_cr = '1' then
                m_v <= m_a & "000000";
                m_d <= f_s(m_b) - f_s(m_a);
            else
                m_v <= unsigned(signed(m_v) + resize(v_d, 15));
            end if;

            -- t85: how much of it stands here, 1/32 octave of light
            v_m := signed(resize(m_v(14 downto 7), 10)) - s_mo;
            if v_m(9) = '1' then
                e5_mm <= (others => '0');
            elsif v_m(8) = '1' then
                e5_mm <= (others => '1');
            else
                e5_mm <= unsigned(v_m(7 downto 0));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Tables the processor writes, in blanking only: {table, tone, place}, the place goes up by itself
    ---------------------------------------------------------------------------
    p_twa : process(clk)
    begin
        if rising_edge(clk) then
            if w_wa = '1' then
                t_wa <= unsigned(c_a(12 downto 10)) & unsigned(c_a(15 downto 13)) & "000000";
            elsif w_tab = '1' then
                t_wa(5 downto 0) <= t_wa(5 downto 0) + 1;
            end if;
        end if;
    end process;

    g_twe : for i in 0 to 5 generate
        t_we(i) <= w_tab when t_wa(11 downto 9) = i else '0';
    end generate;

    p_rpy : process(clk)
    begin
        if rising_edge(clk) then
            if t_we(0) = '1' then
                r_py(to_integer(t_wa(8 downto 0))) <= std_logic_vector(c_a(13 downto 6));
            end if;
            s_pyq <= r_py(to_integer(e13_k & e13_i));
        end if;
    end process;

    p_rpu : process(clk)
    begin
        if rising_edge(clk) then
            if t_we(1) = '1' then
                r_pu(to_integer(t_wa(8 downto 0))) <= std_logic_vector(c_a(13 downto 6));
            end if;
            s_puq <= r_pu(to_integer(e13_k & e13_i));
        end if;
    end process;

    p_rpv : process(clk)
    begin
        if rising_edge(clk) then
            if t_we(2) = '1' then
                r_pv(to_integer(t_wa(8 downto 0))) <= std_logic_vector(c_a(13 downto 6));
            end if;
            s_pvq <= r_pv(to_integer(e13_k & e13_i));
        end if;
    end process;

    p_rtp : process(clk)
    begin
        if rising_edge(clk) then
            if t_we(3) = '1' then
                r_tp(to_integer(t_wa(8 downto 0))) <= std_logic_vector(c_a(13 downto 6));
            end if;
            s_tpq <= r_tp(to_integer(e4_k & e4_g));
        end if;
    end process;

    p_ris : process(clk)
    begin
        if rising_edge(clk) then
            if t_we(4) = '1' then
                r_is(to_integer(t_wa(8 downto 6) & t_wa(4 downto 0))) <= std_logic_vector(c_a(15 downto 0));
            end if;
            s_isq <= r_is(to_integer(e2_k & w_h));
        end if;
    end process;

    p_rbr : process(clk)
    begin
        if rising_edge(clk) then
            if t_we(5) = '1' then
                r_br(to_integer(t_wa(8 downto 0))) <= std_logic_vector(c_a(13 downto 6));
            end if;
            s_brq <= r_br(to_integer(b_a));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- How far below its ridge a pixel is, for every column of 8 pixels: the tone K of the line above and the ink lost since that tone began, D
    -- (1/1024 octave). On a column's middle pixel (t82, q = 1), with k its tone there: the same tone: D grows by the table's step; a
    -- nearer one: a ridge, D = 0; a farther one: never seen the ridge, D = most. Then no more than the neighbours of that tone have,
    -- plus the way across: so the ink runs down and sideways from every ridge. A neighbour still above the ridge counts as 0, where
    -- the ground leans up: the ridge is somewhere between the two.
    -- w0 w1 w2 = the column to the left, this one, the one to the right, as the line above left them.
    -- The pixels between the middles of w1 and w2 are at t82 while they stand there, and take their D from both.
    ---------------------------------------------------------------------------
    w_h  <= w_rc(4 downto 0) xor (w_rc(5) & w_rc(7) & w_rc(6) & '0' & w_rc(5));
    w_dt <= r_fy(0) & r_fy(1) & r_fy(2) & r_row(0);
    w_ea <= '1' when w1_k = e2_k else '0';
    w_eb <= '1' when w2_k = e2_k else '0';
    w_up <= '0' when e2_v > 160 and (r_top and r_fst) = '0' else '1';             -- leans up (the picture's first line always does)
    w_a1 <= '1' when w1_k < e2_k and p_av(86) = '1' else '0';                     -- still above the ridge (a column outside the picture is not)
    w_a2 <= '1' when w2_k < e2_k and p_av(78) = '1' else '0';

    p_rws : process(clk)
    begin
        if rising_edge(clk) then
            if w_we = '1' then
                r_ws(to_integer(w_rc - 2)) <= std_logic_vector(w_qc) & std_logic_vector(w_ac);
            end if;
            s_wsq <= r_ws(to_integer(w_rc));
        end if;
    end process;

    p_dst : process(clk)
        variable v_q : unsigned(2 downto 0);
        variable v_o : unsigned(12 downto 0);
        variable v_r : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            v_q := s_x(2 downto 0);
            if s_x(10 downto 3) = 0 then
                w_rc <= to_unsigned(248, 8);
            elsif v_q = 0 then
                w_rc <= w_rc + 1;
            end if;
            if v_q = 0 then
                w0_k <= w1_k;
                w0_d <= w1_d;
                w1_k <= w2_k;
                w1_d <= w2_d;
                w2_k <= unsigned(s_wsq(15 downto 13));
                w2_d <= unsigned(s_wsq(12 downto 0));
                if r_top = '1' and r_fst = '1' then
                    w2_k <= (others => '0');
                    w2_d <= (others => '1');
                end if;
            end if;
            -- which of the three has this tone
            if v_q = 1 then
                w_qc <= e2_k;
                w_ow <= w_ea;
                w_ri <= w_eb;
                w_le <= '0';
                if w0_k = e2_k then
                    w_le <= '1';
                end if;
                w_lt <= w_a1;
                w_rz <= w_a2 and w_up;
                w_lz <= '0';
                if w0_k < e2_k and p_av(87) = '1' then
                    w_lz <= w_up;
                end if;
            end if;
            -- three sums: its own D + the step, the right one's + the way across, the left one's
            if v_q = 2 then
                w_ad <= unsigned(s_isq);
            elsif s_vc(1) = '1' then
                w_ad <= to_unsigned(11456, 16);
            elsif s_vc(0) = '1' then
                w_ad <= to_unsigned(8592, 16);
            else
                w_ad <= to_unsigned(5728, 16);
            end if;
            case to_integer(v_q) is
                when 3      => v_o := w1_d;
                when 4      => v_o := w2_d and (12 downto 0 => not w_rz);
                when others => v_o := w0_d and (12 downto 0 => not w_lz);
            end case;
            w_sm <= resize(v_o & w_dt, 18) + w_ad;
            -- the least of them
            w_we <= '0';
            case to_integer(v_q) is
                when 3      => w_sel <= w_ow;
                when 4      => w_sel <= w_ri or w_rz;
                when 5      => w_sel <= w_le or w_lz;
                when others => w_sel <= '0';
            end case;
            if v_q = 3 then
                w_ac <= (others => '1');
            elsif v_q = 4 and w_lt = '1' then
                w_ac <= (others => '0');
            elsif w_sel = '1' and w_sm(17 downto 4) < w_ac then
                w_ac <= w_sm(16 downto 4);
            end if;
            if v_q = 6 then
                w_we <= '1';
            end if;

            -- t83: between the two columns, straight: the left one's part runs out, the right one's comes in
            if v_q = 1 then
                e3_ra <= w1_d(12 downto 5) & "000";
                e3_rb <= (others => '0');
            else
                e3_ra <= e3_ra - w1_d(12 downto 5);
                e3_rb <= e3_rb + w2_d(12 downto 5);
            end if;
            e3_ga <= w_ea;
            e3_gb <= w_eb;
            e3_h <= '0';                                                          -- one of them only: the same if the other is still above the ridge, else flat
            if (w_eb = '0' and (w_a2 and w_up) = '0') or (w_ea = '0' and (w_a1 and w_up) = '0') then
                e3_h <= '1';
            end if;
            if w_ea = '1' then
                e3_s <= w1_d(12 downto 5);
            elsif w_eb = '1' then
                e3_s <= w2_d(12 downto 5);
            else
                e3_s <= (others => not w_up);                                     -- neither: a small piece under no ridge is wet if it leans
                e3_h <= '1';                                                      -- up (a ridge starts here), else dry
            end if;
            -- t84
            v_r  := (e3_ra and (10 downto 0 => e3_ga)) + (e3_rb and (10 downto 0 => e3_gb));
            e4_d <= v_r(10 downto 3);
            if e3_h = '1' then
                e4_d <= e3_s;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Streaks of a dry brush: columns three pixels wide (two at 720 lines and SD), a number every 64 lines, straight between them, each column
    -- shifted by its own amount. b_g = the column's streak, from the clock when its first pixel is at t84.
    ---------------------------------------------------------------------------
    b_o <= b7_c(0) & b7_c(2) & b7_c(1) & '0';
    b_s <= b8_y(8 downto 4) + unsigned'("" & not b8_v);
    b_a <= b8_c + unsigned'(b_s(0) & e2_k(0) & b_s(1) & e2_k(1) & b_s(2) & e2_k(2) & b_s(3) & b_s(4) & '0');

    p_brs : process(clk)
        variable v_l : unsigned(1 downto 0);
    begin
        if rising_edge(clk) then
            v_l := "01";
            if s_vc = "00" then
                v_l := "10";
            end if;
            if p_av(77) = '0' then
                b7_p <= "00";
                b7_c <= (others => '0');
            elsif b7_p = v_l then
                b7_p <= "00";
                b7_c <= b7_c + 1;
            else
                b7_p <= b7_p + 1;
            end if;
            b8_c <= b7_c;
            b8_y <= y_l(10 downto 2) + b_o;
            b8_v <= '0';
            if b7_p = 0 then
                b8_v <= '1';
            end if;
            b_v <= b_v(4 downto 1) & b8_v;
            if b8_v = '1' then
                b_f1 <= b8_y(3 downto 0);
            end if;
            if b_v(1) = '1' then
                b_0 <= signed(s_brq);
            end if;
            if b_v(2) = '1' then
                b_1  <= signed(s_brq);
                b_f2 <= b_f1;
            end if;
            if b_v(3) = '1' then
                b_d  <= resize(b_1, 9) - resize(b_0, 9);
                b_0d <= b_0;
            end if;
            if b_v(4) = '1' then
                b_p  <= f_mul(b_d, b_f2);
                b_0e <= b_0d;
            end if;
            if b_v(5) = '1' then
                b_g <= b_0e + resize(b_p(12 downto 4), 8);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Firs on the next nearer ridge. Two rows of them, cells 48 pixels wide, half a cell apart; the table has, for every half cell and rank of
    -- the ridge, where the tree of each row stands and how wide it is at the foot. A tree is the ground within that width, less the
    -- higher up: distance to the ridge below + distance from its middle line.
    ---------------------------------------------------------------------------
    p_rfi : process(clk)
    begin
        if rising_edge(clk) then
            s_fiq <= r_fi(to_integer(f2_h & e2_j(1 downto 0)));
        end if;
    end process;

    p_fir : process(clk)
        variable v_p : unsigned(4 downto 0);
        variable v_h : unsigned(2 downto 0);
        variable v_e : signed(11 downto 0);
        variable v_m : unsigned(3 downto 0);
        variable v_c : unsigned(3 downto 0);
        function f_e(q : unsigned(9 downto 0); a : signed(5 downto 0); n : std_logic) return unsigned is
            variable e : signed(11 downto 0);
        begin
            e := signed(resize(q, 12)) + resize(a & "00", 12);
            if n = '1' or (e(11) = '0' and e(10 downto 4) /= "0000000") then
                return "1111";
            elsif e(11) = '1' then
                return "0000";
            end if;
            return unsigned(e(3 downto 0));
        end function;
    begin
        if rising_edge(clk) then
            -- t82: half a cell = 24 pixels
            v_p := f2_p + unsigned'(s_two & not s_two);
            if p_av(82) = '0' then
                f2_p <= (others => '0');
                f2_h <= (others => '0');
                if s_vc(1) = '1' then
                    f2_h <= to_unsigned(10, 6);
                end if;
            elsif v_p(4 downto 3) = "11" then
                f2_p <= "00" & v_p(2 downto 0);
                f2_h <= f2_h + 1;
            else
                f2_p <= v_p;
            end if;
            -- t83, t84
            f3_p <= f2_p;
            f3_h <= f2_h(0);
            v_h  := resize(f3_p(4 downto 3), 3) + 3;
            f4_a <= '0' & f3_p;
            f4_b <= '0' & f3_p;
            if f3_h = '1' then
                f4_a(5 downto 3) <= v_h;
            else
                f4_b(5 downto 3) <= v_h;
            end if;
            f4_r <= s_fiq;
            -- t85: from the tree's middle line (32 less: the top bit turned over)
            f5_a  <= signed((f4_a + unsigned(f4_r(15 downto 13))) xor "100000");
            f5_ha <= unsigned(f4_r(12 downto 8));
            f5_b  <= signed((f4_b + unsigned(f4_r(7 downto 5))) xor "100000");
            f5_hb <= unsigned(f4_r(4 downto 0));
            -- t86
            f6_a <= f_s(unsigned(f5_a(4 downto 0)) xor (4 downto 0 => f5_a(5))) - f_s(f5_ha);
            f6_b <= f_s(unsigned(f5_b(4 downto 0)) xor (4 downto 0 => f5_b(5))) - f_s(f5_hb);
            f6_na <= '0';
            f6_nb <= '0';
            if f5_ha = 0 then
                f6_na <= '1';
            end if;
            if f5_hb = 0 then
                f6_nb <= '1';
            end if;
            -- t87, t88: quarter pixels outside the tree, the nearer of the two
            f7_a <= f_e(e6_q, f6_a, f6_na);
            f7_b <= f_e(e6_q, f6_b, f6_nb);
            v_m  := f7_b;
            if f7_a < f7_b then
                v_m := f7_a;
            end if;
            f8_e <= v_m;
            f8_v <= not (v_m(3) and (v_m(2) or v_m(1)));
            -- t89: its ink: soft edge, lighter further away, mist
            e8_j <= s_nm - e7_k;
            case to_integer(e8_j) is
                when 1      => v_c := x"3";
                when 2      => v_c := x"8";
                when 3      => v_c := x"C";
                when others => v_c := x"F";
            end case;
            f9_t <= resize(f8_e & v_c, 9) + e8_m;
            f9_v <= f8_v;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The ink of a pixel. Everything is an amount of light let through, 1/32 octave a step, and adds up: 0 = full ink, 255 = paper.
    ---------------------------------------------------------------------------
    p_ink : process(clk)
        type t_mw is array (0 to 63) of unsigned(2 downto 0);
        function f_mw return t_mw is                                              -- how much a line's width changes: rank of the ridge, steepness
            variable r : t_mw;
        begin
            for i in 0 to 63 loop
                r(i) := to_unsigned((32 * (26 - 3 * (i / 8)) * (4 + i mod 8) + 682) / 1364, 3);
            end loop;
            return r;
        end function;
        constant C_MW : t_mw := f_mw;
        type t_g1 is array (0 to 7) of unsigned(6 downto 0);
        constant C_G1 : t_g1 := ("0101000", "0101110", "0110100", "0111010", "1000000", "1000110", "1001100", "1010010");   -- 40 + 6 x steepness
        variable v_p : signed(14 downto 0);
        variable v_s : unsigned(10 downto 0);
        variable v_w : signed(10 downto 0);
        variable v_g : signed(8 downto 0);
        variable v_t : unsigned(8 downto 0);
        variable v_u : unsigned(9 downto 0);
        variable v_b : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            -- t82: the tone; how far down to the next ridge (in 1/256 of the tone), x its depth in quarter pixels
            e2_k <= d_k(16 downto 14) and (2 downto 0 => p_av(81));
            e2_j <= s_nm - d_k(16 downto 14);
            e2_g <= not d_k(13 downto 6);
            e2_b <= d_bd(12 downto 3);
            e2_l <= f_mul(f_s(d_bd(12 downto 3)), not d_k(9 downto 6));
            e2_h <= f_mul(f_s(d_bd(12 downto 3)), not d_k(13 downto 10));
            e2_v <= to_signed(192, 10) - d_nl(10 downto 1);                       -- 0 .. 128 where the ground falls away from a ridge above
            -- t83
            v_p  := shift_right(e2_l, 4) + e2_h;
            e3_1 <= unsigned(v_p(13 downto 4));
            e3_k <= e2_k;
            e3_b <= e2_b;
            e3_g <= e2_g;
            e3_v <= e2_v;
            e3_mw <= C_MW(to_integer(e2_j & d_st));
            e3_ok <= '0';
            if s_sw(1) = '1' and e2_j /= 0 and e2_j < 5 and e2_b(9 downto 6) /= "0000" then
                e3_ok <= '1';                                                     -- firs: on the four ridges behind the nearest, where a range is 16 pixels deep or more
            end if;
            -- t84
            e4_0 <= e3_b - e3_1;                                                  -- down from the ridge above
            e4_k <= e3_k;
            e4_g <= e3_g(7 downto 2);
            v_s  := resize(e3_1, 11) + e3_g;
            e4_q <= v_s(10 downto 2);                                             -- up from the ridge below (and only where it is close)
            e4_e <= e3_1(4 downto 1);
            e4_ok <= e3_ok;
            if e3_v(9) = '1' then
                e4_c <= (others => '0');
            elsif e3_v(8) = '1' then
                e4_c <= (others => '1');
            elsif e3_v(7) = '1' and e3_v(6 downto 4) /= "000" then
                e4_c <= (others => '1');                                          -- (none on a wall)
            else
                e4_c <= '0' & unsigned(e3_v(7 downto 1));                         -- shorter on a slope
            end if;
            if e3_v(9) = '1' or e3_v(9 downto 6) = "0000" then
                e4_l <= (others => '0');
            elsif e3_v(8) = '1' then
                e4_l <= "10111111";
            else
                e4_l <= unsigned'((e3_v(7) and e3_v(6)) & (not e3_v(6))) & unsigned(e3_v(5 downto 0));
            end if;
            e4_w <= f_mul(f_s(unsigned'(not l_tl(7) & unsigned(l_tl(6 downto 3)))), e3_mw);
            -- t85
            e5_0  <= e4_0;
            e5_k  <= e4_k;
            e5_w  <= resize(unsigned(e4_w(7 downto 3)), 6) + unsigned'("0" & d_st(2 downto 1)) + 2;
            e5_l  <= e4_l + unsigned'((not d_st) & "00");
            e5_q  <= resize(e4_q, 10) + e4_e;
            e5_c  <= e4_c;
            e5_nk <= not e4_ok;
            e5_d  <= e4_d;
            e5_z  <= e4_d(6 downto 2);
            if e4_d(7) = '1' or e4_d(6 downto 2) > 23 then
                e5_z <= to_unsigned(23, 5);
            end if;
            v_u  := resize(e4_d & '0', 10) + e4_d(7 downto 1);
            e5_m <= v_u(7 downto 0) or (7 downto 0 => v_u(9) or v_u(8));          -- the mist starts at nothing on the ridge
            g_1  <= signed(resize(s_dr, 8)) - signed(resize(C_G1(to_integer(d_st)), 8));
            g_2  <= resize(b_g(7 downto 1), 8) - resize(l_tl(7 downto 1), 8);
            -- t86
            v_w  := f_s(e5_0) - f_s(resize(e5_w, 10));
            e6_ed <= unsigned(v_w(2 downto 0));
            e6_of <= '0';
            if v_w(10) = '1' then
                e6_ed <= "000";
            elsif v_w(9 downto 3) /= "0000000" then
                e6_of <= '1';                                                     -- below the line
            end if;
            v_g  := resize(g_1, 9) + resize(g_2, 9);
            e6_gp <= unsigned(v_g(4 downto 0));
            if v_g(8) = '1' then
                e6_gp <= (others => '0');
            elsif v_g(7 downto 5) /= "000" or v_g(4 downto 3) = "11" then
                e6_gp <= "11000";
            end if;
            e6_l <= e5_l;
            v_b  := e5_q + e5_c;
            v_b(9) := v_b(9) or e5_nk;
            e6_q <= v_b;
            e6_k <= e5_k;
            e6_d <= e5_d;
            e6_t <= unsigned(s_tpq);
            e6_x <= resize(shift_right(f_mul(b_g, e5_z), 4), 9);
            e6_m <= e5_m;
            if e5_mm < e5_m then
                e6_m <= e5_mm;
            end if;
            -- t87
            e7_k <= e6_k;
            v_t  := resize(e6_t, 9) + e6_m;
            e7_s <= v_t(7 downto 0) or (7 downto 0 => v_t(8));
            e7_d <= unsigned(signed(resize(e6_d, 9)) + e6_x);
            e7_m <= e6_m(7 downto 1);
            e7_l <= resize(e6_l, 10) + unsigned'((resize(e6_gp, 6) + unsigned'(e6_ed & "00")) & "000");
            e7_of <= e6_of;
            -- t88
            e8_k <= e7_k;
            e8_m <= e7_m;
            v_u  := resize(e7_s, 10) + e7_d;
            e8_a <= v_u(7 downto 0) or (7 downto 0 => v_u(9) or v_u(8));
            v_u  := e7_l + e7_s(7 downto 1);
            e8_l <= v_u(7 downto 0) or (7 downto 0 => v_u(9) or v_u(8) or e7_of);
            -- t89: the slope's wash or the line along its ridge, the darker of them
            e9_k <= e8_k;
            e9_a <= e8_a;
            if e8_k = 0 then
                e9_a <= (others => '1');
            elsif e8_l < e8_a then
                e9_a <= e8_l;
            end if;
            -- t90: or a fir of the next ridge
            e10_k <= e9_k;
            e10_a <= e9_a;
            if f9_v = '1' and f9_t < e9_a then
                e10_k <= e9_k + 1;
                e10_a <= f9_t(7 downto 0);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Paper, sun, seal, colour
    ---------------------------------------------------------------------------
    p_col : process(clk)
        variable v_s : signed(3 downto 0);
        variable v_c : signed(4 downto 0);
        variable v_a : unsigned(7 downto 0);
        variable v_u : unsigned(3 downto 0);
        variable v_1, v_2, v_3 : std_logic;
        variable v_x : unsigned(5 downto 0);
        variable v_t : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            -- a pixel is 1, 1.5 or 2 of 1080 lines wide: 1 and 2 by turns at 720
            s_tog <= p_on and not s_tog;
            s_two <= s_vc(1) or (s_vc(0) and s_tog);
            -- grain: the same on every field
            if s_fld = '1' then
                r_ls <= "10110011100011110000101";
            elsif p_av(90) = '1' then
                r_ls <= r_ls(17 downto 0) & (r_ls(22 downto 18) xor r_ls(17 downto 13));
            end if;
            v_s := signed(r_ls(3 downto 0));
            case s_dr(5 downto 4) is                                              -- x 3/4, 1, 5/4, 3/2: a dry brush shows the paper
                when "00"   => v_c := resize(not v_s(3 downto 2), 5);
                when "01"   => v_c := (others => '0');
                when "10"   => v_c := resize(v_s(3 downto 2), 5);
                when others => v_c := resize(v_s(3 downto 1), 5);
            end case;
            e_gr <= resize(v_s, 5) + v_c;
            -- t91
            e11_k <= e10_k;
            e11_a <= signed(resize(e10_a, 10)) + e_gr;
            if p_av(91) = '0' then
                e_x <= to_unsigned(676, 11);                                      -- - 1372
                if s_vc(1) = '1' then
                    e_x <= to_unsigned(916, 11);                                  -- (SD shows the middle: 240 further right)
                end if;
            else
                e_x <= e_x + unsigned'(s_two & not s_two);
            end if;
            -- t92
            e12_k <= e11_k;
            e12_i <= unsigned(e11_a(7 downto 2));
            if e11_a(9) = '1' then
                e12_i <= (others => '0');
            elsif e11_a(8) = '1' then
                e12_i <= (others => '1');
            end if;
            e12_z <= '0';
            if e11_k = 0 then
                e12_z <= '1';
            end if;
            v_a   := e_x(7 downto 0) xor (7 downto 0 => e_x(10));
            e12_g <= '0';
            if e_x(9 downto 8) = unsigned'(e_x(10) & e_x(10)) and v_a < h_sun and e5_mm(7 downto 1) < unsigned'(unsigned(r_ls(4 downto 0)) & r_ls(6) & '1') then
                e12_g <= '1';                                                     -- the sun, as far as the mist lets it through
            end if;
            -- the seal: 17 x 17 squares of 4 pixels, line 896 on; at 1756 across (SD: 1500)
            v_u := y_l(5 downto 2);
            l_ro <= '0';
            if y_l(10 downto 7) = "0111" and (y_l(6) = '0' or v_u = 0) then
                l_ro <= '1';
            end if;
            l_r1 <= '0';
            l_r2 <= '0';
            l_r3 <= '0';
            if y_l(6) = '0' then
                if v_u > 1 and v_u < 12 then l_r1 <= '1'; end if;
                if v_u > 6 and v_u < 12 then l_r2 <= '1'; end if;
                if v_u > 11 and v_u < 15 then l_r3 <= '1'; end if;
            end if;
            v_u := e_x(5 downto 2);
            v_1 := '0';
            v_2 := '0';
            v_3 := '0';
            if v_u > 6 and v_u < 10 then v_1 := '1'; end if;
            if (v_u > 1 and v_u < 5) or (v_u > 11 and v_u < 15) then v_2 := '1'; end if;
            if v_u > 1 and v_u < 15 then v_3 := '1'; end if;
            e12_s <= '0';
            if l_ro = '1' and e_x(10 downto 9) = "00" and e_x(8) = not s_vc(1) and e_x(7) = '1' and (e_x(6) = '0' or v_u = 0) then
                e12_s <= '1';
            end if;
            e12_t <= not e_x(6) and ((l_r1 and v_1) or (l_r2 and v_2) or (l_r3 and v_3));
            -- t93: the palette's row and step. Row 0 is the sun's: its last step is the sun's colour, and the seal's
            e13_k <= e12_k;
            e13_i <= e12_i;
            if e12_s = '1' then
                e13_k <= "00" & e12_t;
                e13_i <= (others => '1');
            elsif e12_z = '1' then
                e13_k <= "00" & not e12_g;
                e13_i <= (others => '1');
            elsif e12_g = '1' then
                e13_k <= "000";
            end if;
            -- t94: the tables' outputs    t95
            e14_t <= e13_i(5 downto 4);
            e15_t <= e14_t;
            e15_y <= s_pyq;
            e15_u <= s_puq;
            e15_v <= s_pvq;
            e15_x <= unsigned'(resize(l_fi, 4) & "00") + unsigned'('0' & unsigned(r_ls(4 downto 1)) & '0');
            -- t96: the paper's own light and shade, where little ink covers it
            v_x := (others => '0');
            if e15_t(1) = '1' then
                v_x := e15_x;
            elsif e15_t(0) = '1' then
                v_x := '0' & e15_x(5 downto 1);
            end if;
            v_t := unsigned(not e15_y(7 downto 7)) & unsigned(e15_y(6 downto 0)) & unsigned(not e15_y(7 downto 7)) & unsigned(e15_y(6 downto 6));
            if s_sw(2) = '1' then
                s_ey <= v_t + v_x;
            else
                s_ey <= v_t - v_x;
            end if;
            s_eu <= signed(e15_u) & "00";
            s_ev <= signed(e15_v) & "00";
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
