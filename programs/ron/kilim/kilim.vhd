-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Kilim
-- Author:              czartroniks
--
-- Static everywhere; where the picture is bright, the same static folds into
-- mirror symmetry and becomes ornament. The whole screen is one sheet of
-- black and white static (latent v0.3.0's, at four sizes at once). The screen
-- is cut into square tiles centred on the middle of the picture, and the
-- static is read at a position that has been folded inside the tile: plain
-- in the dark, one mirror, two mirrors or the full eight-way fold as the soft
-- picture gets brighter. Symmetry is the only thing that changes, so the
-- subject appears as woven ornament in a field of noise; the sheet slides
-- under the folds, so plain areas drift and every folded tile turns.
--
-- Engine:
--   picture  box of 4 pixels (2 at SD), then a one-pole average down the
--            screen (r_pic); a table (r_lut, refilled every field) turns the
--            soft level x Camera into a fold: plain / one / two / eight-fold
--   blocks   the fold is latched at the first pixel of every dash-sized block
--            of a screen-fixed grid and held down the block row (r_hold)
--   fold     tile column u and tile row v count in real pixels / field lines;
--            two accumulators carry min(u, T-1-u) and min(v, T-1-v) in dash
--            units (forward to the tile centre, back after it), so the mirror
--            is exact at any grain; the eight-fold swaps them where the row
--            fold is the larger. Each its own adds the tile's own origin
--   static   latent's: a three-table hash of the dash column and row, a fine
--            chain a quarter of the size, four layers of flips
--   output   black / white (or lifted under the camera's colour: Tinted),
--            [1 2 1] on luma (edges replicated), blanked outside a generated
--            avid (parity-locked start, fixed width)
--
-- Latency: 40 clocks in every mode. processing_delay_clks = 40. The pixel
-- path runs 36 clocks behind its own avid, which starts 4 clocks after the
-- source's, so the picture fills the source's active window exactly.
--
-- Register map:
--   registers_in(0)    K1 Grain    size of the static
--   registers_in(1)    K2 Tile     folded square, 24 .. 96 pixels (1080 lines)
--   registers_in(2)    K3 Steps    2 / 3 / 4 fold steps
--   registers_in(3)    K4 Turn     moves the static round a circle a tile across
--   registers_in(4)    K5 Speed    bipolar drift, still at centre
--   registers_in(5)    K6 Camera   camera strength
--   registers_in(6)(0) S7  Motion  Drift / Rock
--   registers_in(6)(1) S8  Tiles   Alike / Each its own
--   registers_in(6)(2) S9  Colour  Blind / Tinted
--   registers_in(6)(3) S10 Way     Fore / Back
--   registers_in(6)(4) S11 Source  Video / Osc
--   registers_in(7)    P12 Order   how much of the tone range folds
--   registers_in(8)    timing ID (3 downto 0)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture kilim of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 40;

    -- "cN" = the register that holds pixel k N clocks after the program's own
    -- avid carried it (that avid starts 4 clocks after the source's).
    constant C_N_Y  : natural := 28;   -- sync ring: data_in -> output in 40
    constant C_N_UV : natural := 31;   -- chroma ring, source-aligned at c31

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

    -- a + b or a - b on one carry chain (sub = '1' subtracts)
    function f_addsub(a, b : signed; sub : std_logic) return signed is
        variable x, y, s : signed(a'length downto 0);
        variable bb      : signed(a'length - 1 downto 0);
    begin
        bb := b;
        if sub = '1' then
            bb := not bb;
        end if;
        x := a & '1';
        y := bb & sub;
        s := x + y;
        return s(a'length downto 1);
    end function;

    -- a held knob follows once it is 4 or more counts away
    function f_move(k, h : unsigned(9 downto 0)) return boolean is
        variable d : signed(10 downto 0);
    begin
        d := signed(resize(k, 11)) - signed(resize(h, 11));
        return not (d(10 downto 2) = "000000000" or d(10 downto 2) = "111111111");
    end function;

    -- a glide: g += (k - g) / 8, g in eighths of a count
    function f_glide(k : unsigned(9 downto 0); g : unsigned(12 downto 0)) return unsigned is
        variable d : signed(13 downto 0);
        variable s : signed(13 downto 0);
    begin
        d := signed('0' & k & "000") - signed('0' & g);
        s := signed('0' & g) + shift_right(d, 3);
        return unsigned(s(12 downto 0));
    end function;

    function f_rot3(v : unsigned(7 downto 0)) return unsigned is
    begin
        return v(4 downto 0) & v(7 downto 5);
    end function;

    function f_vstep_y(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(1138, 12);  -- 480i
            when 4          => return to_unsigned(576, 12);   -- 480p
            when 8          => return to_unsigned(960, 12);   -- 576i
            when 12         => return to_unsigned(480, 12);   -- 576p
            when 5 | 6 | 14 => return to_unsigned(384, 12);   -- 720p
            when 1 | 2 | 10 => return to_unsigned(512, 12);   -- 1080i
            when others     => return to_unsigned(256, 12);   -- 1080p
        end case;
    end function;

    ---------------------------------------------------------------------------
    -- Tables (made by .kilim_work/gen_tables.py; the hash tables are latent's)
    --   C_T1, C_T2, C_T3  the hash: a permutation, state, dot + quarter draws
    --   C_JIT             where each row of dashes starts
    --   C_F1, C_F2, C_F3  the fine chain
    --   C_SC              per-field scales, index = kind(4) & grain(5):
    --                     0..2 dashes per pixel (1080 / 720 / SD),
    --                     3..9 dash rows per field line, 10..14 speed scale by
    --                     field rate, 15 rock rate by field rate
    --   C_R8              0..255 sine
    ---------------------------------------------------------------------------
    type t_rom8   is array (0 to 255) of std_logic_vector(7 downto 0);
    type t_rom16  is array (0 to 255) of std_logic_vector(15 downto 0);
    type t_rom8w  is array (0 to 511) of std_logic_vector(7 downto 0);
    type t_rom16w is array (0 to 511) of std_logic_vector(15 downto 0);

    constant C_T1 : t_rom8 := (
        x"0F", x"44", x"FF", x"00", x"5C", x"C9", x"1C", x"74", x"6A", x"22", x"45", x"0C", x"3A", x"1B", x"6E", x"E6",
        x"05", x"6B", x"02", x"6C", x"07", x"AB", x"70", x"A5", x"DB", x"25", x"3F", x"4F", x"12", x"59", x"4B", x"A9",
        x"D1", x"DE", x"F7", x"0B", x"1A", x"ED", x"F4", x"96", x"9C", x"C2", x"08", x"DC", x"C0", x"CF", x"A4", x"C6",
        x"04", x"48", x"77", x"2D", x"FD", x"85", x"A2", x"65", x"A8", x"7D", x"8D", x"D2", x"FC", x"91", x"DD", x"8B",
        x"2C", x"60", x"E4", x"4A", x"81", x"5E", x"7E", x"73", x"35", x"10", x"B5", x"03", x"1D", x"50", x"C3", x"34",
        x"B3", x"14", x"E9", x"66", x"CB", x"CE", x"2F", x"AE", x"88", x"36", x"52", x"3E", x"E2", x"5B", x"F2", x"EB",
        x"29", x"D3", x"F1", x"FE", x"3C", x"C7", x"57", x"F8", x"CD", x"75", x"55", x"43", x"C8", x"DA", x"15", x"A1",
        x"82", x"58", x"31", x"71", x"97", x"09", x"92", x"32", x"1E", x"41", x"CC", x"E7", x"21", x"87", x"6F", x"EE",
        x"9D", x"7F", x"06", x"E3", x"94", x"23", x"2B", x"8F", x"30", x"D7", x"0D", x"78", x"38", x"20", x"B1", x"DF",
        x"19", x"16", x"5A", x"BA", x"D9", x"83", x"D0", x"9E", x"8C", x"FB", x"49", x"42", x"98", x"A6", x"A3", x"BF",
        x"F6", x"2E", x"9B", x"47", x"B6", x"0E", x"13", x"64", x"86", x"3B", x"76", x"37", x"7B", x"AF", x"93", x"B7",
        x"BB", x"4E", x"B8", x"24", x"51", x"F0", x"54", x"5F", x"69", x"E1", x"F5", x"6D", x"D4", x"9A", x"A0", x"BC",
        x"18", x"E8", x"EF", x"2A", x"99", x"BE", x"CA", x"90", x"7A", x"62", x"AC", x"8A", x"28", x"40", x"56", x"B4",
        x"C1", x"AD", x"84", x"B2", x"D8", x"67", x"E5", x"EA", x"7C", x"D6", x"63", x"26", x"53", x"68", x"F3", x"8E",
        x"E0", x"3D", x"72", x"B9", x"C4", x"46", x"01", x"79", x"61", x"4D", x"17", x"AA", x"D5", x"0A", x"5D", x"FA",
        x"B0", x"F9", x"1F", x"4C", x"11", x"BD", x"33", x"A7", x"EC", x"95", x"9F", x"89", x"80", x"39", x"C5", x"27");
    constant C_T2 : t_rom16 := (
        x"06FE", x"258E", x"2EB4", x"2DC1", x"29DA", x"235E", x"2E05", x"00FA", x"1BDC", x"39CE", x"16D9", x"0365", x"21B3", x"0E83", x"0D1A", x"1982",
        x"1ACF", x"0035", x"2FF6", x"14EC", x"1FD7", x"2ECB", x"099B", x"0A25", x"00E5", x"1D4D", x"1933", x"2916", x"076D", x"0C74", x"1B40", x"3F3E",
        x"1D1B", x"0C72", x"1393", x"262B", x"1023", x"0856", x"393A", x"2106", x"348A", x"3EA0", x"2866", x"3B3C", x"06C2", x"2839", x"190D", x"1803",
        x"2CDD", x"3212", x"192C", x"0062", x"1D60", x"224F", x"3BC4", x"0159", x"3038", x"24A2", x"3908", x"253B", x"0BCA", x"01F4", x"360C", x"3CBC",
        x"1FBE", x"0F00", x"2864", x"0FA6", x"297F", x"3D55", x"3EFC", x"398C", x"1D11", x"15ED", x"17D8", x"3A46", x"3380", x"3A1D", x"1390", x"18E0",
        x"127B", x"0E4E", x"32AD", x"17AF", x"2F69", x"3510", x"3B9D", x"3577", x"042E", x"2B20", x"11A5", x"3541", x"329E", x"01AB", x"247A", x"22C7",
        x"3745", x"0DC0", x"3618", x"0ACC", x"3178", x"0343", x"31C8", x"1C68", x"0453", x"08B9", x"3CBF", x"2534", x"3889", x"1EA3", x"3631", x"15FD",
        x"1EAC", x"0970", x"1B6F", x"3E50", x"20B0", x"02EE", x"3FBD", x"0EB8", x"1CE3", x"0715", x"1A5F", x"3C88", x"241C", x"2DD4", x"16F9", x"34D5",
        x"04DE", x"3F0B", x"3A2A", x"1476", x"0C02", x"1C1E", x"34F7", x"3614", x"127D", x"2E58", x"05F2", x"1A61", x"053D", x"2F97", x"10D1", x"174A",
        x"0285", x"207E", x"135B", x"066B", x"38AA", x"3163", x"028B", x"25A1", x"0E37", x"170A", x"0FD2", x"2C5C", x"1EA8", x"2AFB", x"3786", x"30EA",
        x"225A", x"2C67", x"26E1", x"3026", x"2379", x"35F3", x"1248", x"2228", x"10A7", x"2B30", x"1399", x"2651", x"382F", x"1896", x"2A92", x"2D21",
        x"1B6A", x"2709", x"2057", x"235D", x"1F54", x"0D0E", x"0895", x"3C27", x"09E4", x"15B7", x"2404", x"05A9", x"2D2D", x"1181", x"316E", x"2C1F",
        x"0687", x"3DC6", x"34B5", x"1573", x"0AF5", x"274C", x"1EE2", x"03AE", x"0413", x"3B32", x"3719", x"3D94", x"098F", x"30C3", x"0B98", x"334B",
        x"1452", x"20D0", x"106C", x"0B22", x"2A49", x"29C9", x"27BB", x"0F42", x"2BCD", x"3229", x"3F71", x"1FB6", x"07F1", x"0CF0", x"21E7", x"11D3",
        x"1C8D", x"3344", x"33EF", x"27C5", x"11DF", x"2AA4", x"2B91", x"3736", x"21BA", x"169C", x"05B1", x"269A", x"1AFF", x"0324", x"0275", x"0B0F",
        x"389F", x"18D6", x"0AE8", x"0D3F", x"23E9", x"3D7C", x"1217", x"1401", x"2884", x"3EF8", x"2F07", x"08DB", x"16E6", x"01B2", x"0747", x"3AEB");
    constant C_T3 : t_rom16 := (
        x"286B", x"BAB9", x"044F", x"D549", x"558C", x"1FF8", x"FE64", x"F7AA", x"B819", x"C2FF", x"6E21", x"7E46", x"F095", x"58CF", x"928C", x"79C2",
        x"5275", x"8738", x"9CA6", x"ADA7", x"3BD5", x"5962", x"F4DB", x"DD4D", x"A266", x"6A73", x"AA35", x"862B", x"B510", x"1B43", x"894B", x"8B64",
        x"D28F", x"9332", x"12EE", x"EE5E", x"995F", x"80B8", x"3174", x"0D1C", x"F987", x"C965", x"62F6", x"6F4C", x"D6CF", x"14BD", x"E399", x"0FD9",
        x"8A0A", x"D061", x"B3A8", x"EB34", x"77E8", x"8321", x"ED9D", x"A9B1", x"8D03", x"C038", x"43B3", x"4131", x"CFB7", x"BBFA", x"B49B", x"A151",
        x"0111", x"5E93", x"CCE1", x"2422", x"7106", x"42CA", x"1CE5", x"4785", x"73D8", x"907E", x"7B6A", x"EC14", x"B2D0", x"65EC", x"00E0", x"1A79",
        x"0B32", x"079F", x"0213", x"3F86", x"697F", x"2D0F", x"3393", x"7C0E", x"DE57", x"3892", x"BD67", x"4DA2", x"E4B7", x"761A", x"3E55", x"E634",
        x"2FC7", x"2E99", x"5CE0", x"1532", x"C8F6", x"9E76", x"8431", x"B779", x"089D", x"6103", x"9105", x"AE24", x"2798", x"8258", x"9A2C", x"EACC",
        x"0306", x"A497", x"236F", x"FF4F", x"E99A", x"9429", x"C690", x"4418", x"8F23", x"3493", x"0948", x"4BE8", x"CED8", x"19E1", x"B030", x"CD3F",
        x"746B", x"53EC", x"F2B3", x"51C4", x"C382", x"F526", x"9D4E", x"851A", x"1674", x"D472", x"CA24", x"C4BF", x"46B5", x"BF4C", x"AC58", x"4C77",
        x"2AF5", x"6BAB", x"E7EE", x"68F9", x"78FD", x"7D2A", x"DB74", x"B163", x"5679", x"E8B5", x"4AB5", x"888F", x"8C6D", x"F18A", x"CB27", x"72A7",
        x"A5F3", x"F3E8", x"4595", x"DF4D", x"3201", x"C569", x"407B", x"571D", x"3A7F", x"13C5", x"95D9", x"81B0", x"2972", x"50A2", x"1EED", x"0E34",
        x"376C", x"20D4", x"2B14", x"1883", x"C761", x"4E8A", x"63A1", x"A820", x"3544", x"212E", x"BEB9", x"F89C", x"A00E", x"665A", x"7FA3", x"D31C",
        x"D965", x"F64F", x"70A1", x"67A6", x"BC85", x"5D28", x"1793", x"98B2", x"EF9B", x"D7EB", x"DA02", x"3CD9", x"1014", x"5B75", x"AF7A", x"5A98",
        x"E0C4", x"FA35", x"FB98", x"E5D3", x"0547", x"B94A", x"6D44", x"DC9A", x"9BB4", x"A648", x"6CC2", x"258C", x"9750", x"B61B", x"E1CA", x"497B",
        x"222D", x"C147", x"0A83", x"3077", x"6078", x"2CEE", x"11FB", x"54F4", x"39E5", x"4F8A", x"7ABC", x"4813", x"D8B1", x"ABB8", x"36BB", x"8ECE",
        x"FD2F", x"5FD0", x"E2B8", x"6400", x"75D1", x"FC68", x"9F59", x"2604", x"1D1C", x"0670", x"A7CA", x"0CCD", x"A3C7", x"D10A", x"96B4", x"3D92");
    constant C_JIT : t_rom8 := (
        x"A5", x"2E", x"4F", x"7D", x"E6", x"62", x"6D", x"F3", x"AE", x"F8", x"40", x"BB", x"34", x"7E", x"37", x"83",
        x"DF", x"8A", x"71", x"2A", x"B9", x"93", x"C1", x"3C", x"20", x"48", x"B6", x"EC", x"6E", x"F8", x"55", x"D6",
        x"22", x"5C", x"42", x"F7", x"9F", x"37", x"A1", x"B1", x"61", x"4B", x"5E", x"E1", x"10", x"15", x"CE", x"D6",
        x"32", x"09", x"D3", x"6A", x"F5", x"57", x"EC", x"C7", x"6E", x"94", x"A4", x"2B", x"D5", x"6F", x"13", x"03",
        x"90", x"40", x"F4", x"7D", x"91", x"39", x"43", x"AD", x"6D", x"84", x"54", x"81", x"44", x"32", x"7E", x"BB",
        x"55", x"65", x"07", x"57", x"29", x"98", x"3A", x"4E", x"07", x"ED", x"27", x"83", x"78", x"23", x"A8", x"85",
        x"87", x"98", x"79", x"C8", x"84", x"5C", x"B9", x"7D", x"28", x"E2", x"86", x"0C", x"17", x"0E", x"49", x"88",
        x"47", x"FD", x"3A", x"BA", x"AC", x"A0", x"7E", x"CE", x"30", x"43", x"70", x"E2", x"D5", x"4B", x"92", x"8E",
        x"AD", x"64", x"B8", x"BA", x"18", x"DB", x"44", x"B5", x"1E", x"A5", x"00", x"F9", x"46", x"50", x"31", x"95",
        x"D1", x"25", x"04", x"E9", x"79", x"00", x"06", x"A7", x"47", x"A9", x"26", x"28", x"DA", x"BE", x"AD", x"AB",
        x"21", x"80", x"AA", x"A0", x"B5", x"F1", x"F6", x"45", x"73", x"73", x"60", x"42", x"45", x"B8", x"76", x"A8",
        x"79", x"48", x"F7", x"DE", x"C2", x"25", x"AC", x"4E", x"8D", x"06", x"47", x"F0", x"53", x"EC", x"83", x"00",
        x"30", x"A9", x"96", x"DB", x"88", x"91", x"35", x"1A", x"2F", x"6E", x"4C", x"5A", x"4F", x"62", x"36", x"32",
        x"38", x"7A", x"64", x"14", x"FF", x"88", x"6F", x"2F", x"1E", x"FE", x"0D", x"78", x"31", x"07", x"5D", x"FA",
        x"73", x"1A", x"4D", x"D4", x"F1", x"E9", x"07", x"4B", x"42", x"F0", x"EE", x"63", x"76", x"D2", x"7E", x"7B",
        x"41", x"FE", x"B1", x"22", x"D0", x"F7", x"E9", x"B2", x"9A", x"6C", x"F6", x"11", x"06", x"D8", x"78", x"00");
    constant C_SC : t_rom16w := (
        x"8000", x"7624", x"6D0A", x"64A4", x"5CE3", x"55BC", x"4F21", x"4909", x"4368", x"3E37", x"396C", x"3500", x"30EB", x"2D26", x"29AC", x"2676",
        x"2380", x"20C4", x"1E3E", x"1BE9", x"19C3", x"17C7", x"15F2", x"1441", x"12B2", x"1141", x"0FED", x"0EB3", x"0D91", x"0C85", x"0B8F", x"0AAB",
        x"8000", x"8000", x"8000", x"8000", x"8000", x"8000", x"76B2", x"6D8D", x"651D", x"5D53", x"5622", x"4F80", x"4960", x"43B9", x"3E82", x"39B1",
        x"3540", x"3125", x"2D5C", x"29DE", x"26A4", x"23AA", x"20EB", x"1E62", x"1C0B", x"19E2", x"17E3", x"160C", x"145A", x"12C8", x"1156", x"1000",
        x"8000", x"8000", x"8000", x"8000", x"8000", x"8000", x"8000", x"8000", x"8000", x"7C6E", x"72D9", x"6A00", x"61D6", x"5A4C", x"5358", x"4CEC",
        x"46FF", x"4187", x"3C7B", x"37D2", x"3386", x"2F8E", x"2BE4", x"2882", x"2564", x"2282", x"1FDA", x"1D66", x"1B22", x"190B", x"171D", x"1555",
        x"8000", x"7624", x"6D0A", x"64A4", x"5CE3", x"55BC", x"4F21", x"4909", x"4368", x"3E37", x"396C", x"3500", x"30EB", x"2D26", x"29AC", x"2676",
        x"2380", x"20C4", x"1E3E", x"1BE9", x"19C3", x"17C7", x"15F2", x"1441", x"12B2", x"1141", x"0FED", x"0EB3", x"0D91", x"0C85", x"0B8F", x"0AAB",
        x"8000", x"8000", x"8000", x"8000", x"8000", x"8000", x"76B2", x"6D8D", x"651D", x"5D53", x"5622", x"4F80", x"4960", x"43B9", x"3E82", x"39B1",
        x"3540", x"3125", x"2D5C", x"29DE", x"26A4", x"23AA", x"20EB", x"1E62", x"1C0B", x"19E2", x"17E3", x"160C", x"145A", x"12C8", x"1156", x"1000",
        x"FFFF", x"EC48", x"DA14", x"C948", x"B9C7", x"AB77", x"9E42", x"9211", x"86D1", x"7C6E", x"72D9", x"6A00", x"61D6", x"5A4C", x"5358", x"4CEC",
        x"46FF", x"4187", x"3C7B", x"37D2", x"3386", x"2F8E", x"2BE4", x"2882", x"2564", x"2282", x"1FDA", x"1D66", x"1B22", x"190B", x"171D", x"1555",
        x"FFFF", x"FFFF", x"F557", x"E271", x"D100", x"C0E6", x"B20A", x"A453", x"97AB", x"8BFC", x"8134", x"7740", x"6E10", x"6596", x"5DC3", x"568A",
        x"4FDF", x"49B8", x"440B", x"3ECD", x"39F6", x"357F", x"3160", x"2D93", x"2A10", x"26D3", x"23D5", x"2112", x"1E86", x"1C2C", x"1A01", x"1800",
        x"F000", x"DD83", x"CC73", x"BCB3", x"AE2A", x"A0C0", x"945E", x"88F0", x"7E64", x"74A7", x"6BAB", x"6360", x"5BB8", x"54A8", x"4E22", x"481D",
        x"428F", x"3D6F", x"38B3", x"3455", x"304D", x"2C95", x"2926", x"25FA", x"230D", x"205A", x"1DDC", x"1B8F", x"1970", x"177A", x"15AB", x"1400",
        x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"EE80", x"DC21", x"CB2C", x"BB85", x"AD14",
        x"9FBF", x"9370", x"8815", x"7D9A", x"73ED", x"6AFF", x"62C1", x"5B25", x"5420", x"4DA5", x"47AA", x"4225", x"3D0D", x"3859", x"3402", x"3000",
        x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FCC8", x"E94F", x"D756", x"C6C0", x"B771", x"A94F", x"9C45", x"903B",
        x"851F", x"7ADE", x"7167", x"68AB", x"609B", x"592A", x"524B", x"4BF5", x"461B", x"40B4", x"3BB8", x"371F", x"32E0", x"2EF5", x"2B57", x"2800",
        x"0163", x"0148", x"012F", x"0117", x"0102", x"00EE", x"00DC", x"00CB", x"00BB", x"00AD", x"009F", x"0093", x"0088", x"007D", x"0074", x"006B",
        x"0063", x"005B", x"0054", x"004D", x"0047", x"0042", x"003D", x"0038", x"0034", x"0030", x"002C", x"0029", x"0026", x"0023", x"0020", x"001E",
        x"01AA", x"0189", x"016B", x"014F", x"0135", x"011D", x"0108", x"00F3", x"00E0", x"00CF", x"00BF", x"00B0", x"00A3", x"0096", x"008B", x"0080",
        x"0076", x"006D", x"0065", x"005D", x"0056", x"004F", x"0049", x"0043", x"003E", x"0039", x"0035", x"0031", x"002D", x"002A", x"0026", x"0024",
        x"02C6", x"0290", x"025D", x"022F", x"0204", x"01DC", x"01B7", x"0195", x"0176", x"0159", x"013F", x"0126", x"010F", x"00FB", x"00E7", x"00D5",
        x"00C5", x"00B6", x"00A8", x"009B", x"008F", x"0084", x"007A", x"0070", x"0068", x"0060", x"0058", x"0052", x"004B", x"0045", x"0040", x"003B",
        x"0355", x"0313", x"02D6", x"029E", x"026B", x"023B", x"020F", x"01E6", x"01C1", x"019E", x"017E", x"0161", x"0146", x"012D", x"0116", x"0100",
        x"00EC", x"00DA", x"00C9", x"00BA", x"00AC", x"009E", x"0092", x"0087", x"007D", x"0073", x"006A", x"0062", x"005A", x"0053", x"004D", x"0047",
        x"0378", x"0334", x"02F4", x"02BA", x"0284", x"0253", x"0225", x"01FB", x"01D4", x"01B0", x"018E", x"0170", x"0153", x"0139", x"0121", x"010B",
        x"00F6", x"00E3", x"00D2", x"00C2", x"00B3", x"00A5", x"0098", x"008D", x"0082", x"0078", x"006E", x"0066", x"005E", x"0057", x"0050", x"004A",
        x"006B", x"0080", x"00D5", x"0100", x"010A", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000");
    constant C_R8 : t_rom8w := (
        x"00", x"03", x"06", x"09", x"0C", x"10", x"13", x"16", x"19", x"1C", x"1F", x"22", x"25", x"28", x"2B", x"2E",
        x"31", x"33", x"36", x"39", x"3C", x"3F", x"41", x"44", x"47", x"49", x"4C", x"4E", x"51", x"53", x"55", x"58",
        x"5A", x"5C", x"5E", x"60", x"62", x"64", x"66", x"68", x"6A", x"6B", x"6D", x"6F", x"70", x"71", x"73", x"74",
        x"75", x"76", x"78", x"79", x"7A", x"7A", x"7B", x"7C", x"7D", x"7D", x"7E", x"7E", x"7E", x"7F", x"7F", x"7F",
        x"7F", x"7F", x"7F", x"7F", x"7E", x"7E", x"7E", x"7D", x"7D", x"7C", x"7B", x"7A", x"7A", x"79", x"78", x"76",
        x"75", x"74", x"73", x"71", x"70", x"6F", x"6D", x"6B", x"6A", x"68", x"66", x"64", x"62", x"60", x"5E", x"5C",
        x"5A", x"58", x"55", x"53", x"51", x"4E", x"4C", x"49", x"47", x"44", x"41", x"3F", x"3C", x"39", x"36", x"33",
        x"31", x"2E", x"2B", x"28", x"25", x"22", x"1F", x"1C", x"19", x"16", x"13", x"10", x"0C", x"09", x"06", x"03",
        x"00", x"FD", x"FA", x"F7", x"F4", x"F0", x"ED", x"EA", x"E7", x"E4", x"E1", x"DE", x"DB", x"D8", x"D5", x"D2",
        x"CF", x"CD", x"CA", x"C7", x"C4", x"C1", x"BF", x"BC", x"B9", x"B7", x"B4", x"B2", x"AF", x"AD", x"AB", x"A8",
        x"A6", x"A4", x"A2", x"A0", x"9E", x"9C", x"9A", x"98", x"96", x"95", x"93", x"91", x"90", x"8F", x"8D", x"8C",
        x"8B", x"8A", x"88", x"87", x"86", x"86", x"85", x"84", x"83", x"83", x"82", x"82", x"82", x"81", x"81", x"81",
        x"81", x"81", x"81", x"81", x"82", x"82", x"82", x"83", x"83", x"84", x"85", x"86", x"86", x"87", x"88", x"8A",
        x"8B", x"8C", x"8D", x"8F", x"90", x"91", x"93", x"95", x"96", x"98", x"9A", x"9C", x"9E", x"A0", x"A2", x"A4",
        x"A6", x"A8", x"AB", x"AD", x"AF", x"B2", x"B4", x"B7", x"B9", x"BC", x"BF", x"C1", x"C4", x"C7", x"CA", x"CD",
        x"CF", x"D2", x"D5", x"D8", x"DB", x"DE", x"E1", x"E4", x"E7", x"EA", x"ED", x"F0", x"F4", x"F7", x"FA", x"FD",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00");
    constant C_F1 : t_rom8 := (
        x"90", x"5C", x"81", x"6D", x"30", x"E8", x"57", x"42", x"F6", x"DF", x"2E", x"F8", x"E5", x"D5", x"35", x"A5",
        x"3B", x"62", x"CC", x"32", x"D8", x"B2", x"3F", x"9B", x"67", x"54", x"7F", x"83", x"F1", x"7D", x"C6", x"77",
        x"37", x"50", x"76", x"56", x"A3", x"DE", x"43", x"AA", x"E4", x"22", x"D1", x"FA", x"12", x"38", x"BC", x"A7",
        x"6C", x"5A", x"CF", x"84", x"26", x"18", x"F0", x"07", x"9A", x"06", x"91", x"F7", x"B5", x"7E", x"B0", x"C2",
        x"E7", x"2D", x"61", x"B8", x"00", x"05", x"9C", x"B9", x"EE", x"1B", x"FC", x"4D", x"23", x"09", x"19", x"85",
        x"74", x"8A", x"3D", x"F2", x"1C", x"7A", x"1D", x"0B", x"CE", x"C1", x"AD", x"8C", x"34", x"0E", x"71", x"ED",
        x"17", x"DB", x"98", x"96", x"79", x"89", x"16", x"80", x"BD", x"75", x"60", x"FB", x"3E", x"FD", x"F3", x"A0",
        x"4B", x"BA", x"47", x"15", x"52", x"1A", x"7C", x"70", x"59", x"0A", x"F4", x"58", x"BF", x"65", x"8D", x"E6",
        x"11", x"AF", x"D6", x"FE", x"A6", x"B7", x"29", x"6B", x"B6", x"A1", x"9D", x"01", x"39", x"B3", x"08", x"C7",
        x"41", x"9F", x"8E", x"D7", x"20", x"D4", x"48", x"03", x"66", x"E9", x"8F", x"2A", x"AB", x"46", x"2F", x"A4",
        x"DA", x"99", x"88", x"CA", x"10", x"C4", x"53", x"EA", x"C0", x"8B", x"27", x"5B", x"D2", x"D0", x"DD", x"72",
        x"4C", x"97", x"6E", x"95", x"4E", x"44", x"13", x"94", x"B4", x"1E", x"EB", x"0D", x"33", x"36", x"3A", x"AC",
        x"55", x"C9", x"BB", x"25", x"31", x"3C", x"4A", x"28", x"C8", x"C5", x"4F", x"EF", x"6F", x"A9", x"45", x"51",
        x"92", x"E3", x"40", x"49", x"9E", x"68", x"F5", x"5D", x"D9", x"CD", x"73", x"64", x"1F", x"E1", x"D3", x"C3",
        x"21", x"69", x"6A", x"DC", x"93", x"2B", x"04", x"B1", x"02", x"E0", x"5E", x"2C", x"78", x"BE", x"CB", x"7B",
        x"0C", x"14", x"5F", x"AE", x"24", x"A8", x"E2", x"82", x"86", x"EC", x"63", x"FF", x"0F", x"F9", x"A2", x"87");
    constant C_F2 : t_rom8 := (
        x"C4", x"06", x"E2", x"84", x"A8", x"77", x"9E", x"E1", x"69", x"C0", x"9D", x"71", x"01", x"21", x"93", x"4F",
        x"B2", x"CB", x"64", x"F9", x"6F", x"44", x"4D", x"F2", x"57", x"29", x"C8", x"96", x"03", x"EF", x"46", x"40",
        x"3D", x"F8", x"B1", x"BA", x"A1", x"CD", x"78", x"37", x"CA", x"B3", x"C7", x"05", x"AB", x"97", x"16", x"38",
        x"DE", x"55", x"C3", x"AC", x"54", x"17", x"EC", x"D2", x"BC", x"A3", x"3B", x"D4", x"FF", x"AF", x"7C", x"8C",
        x"C5", x"72", x"F3", x"13", x"2A", x"81", x"22", x"5A", x"B6", x"3A", x"EE", x"CC", x"9B", x"63", x"86", x"6B",
        x"1B", x"0E", x"E6", x"61", x"3C", x"1E", x"6D", x"6C", x"8A", x"50", x"43", x"7E", x"10", x"28", x"ED", x"5C",
        x"66", x"30", x"A0", x"1C", x"DB", x"0C", x"D3", x"D5", x"35", x"EB", x"F4", x"07", x"D1", x"E4", x"F6", x"20",
        x"1D", x"19", x"B7", x"1A", x"D9", x"FD", x"53", x"08", x"2F", x"C1", x"B8", x"5D", x"7F", x"33", x"C9", x"7A",
        x"5B", x"E9", x"8D", x"39", x"68", x"80", x"34", x"E7", x"D8", x"42", x"FB", x"60", x"A9", x"C2", x"32", x"4E",
        x"12", x"00", x"58", x"99", x"C6", x"74", x"18", x"7D", x"95", x"6A", x"87", x"FE", x"25", x"A5", x"F1", x"49",
        x"EA", x"BF", x"92", x"F7", x"91", x"B9", x"4A", x"90", x"4B", x"B4", x"26", x"B5", x"4C", x"0F", x"27", x"6E",
        x"5F", x"8B", x"82", x"AE", x"24", x"FA", x"70", x"73", x"E0", x"BB", x"11", x"E8", x"89", x"59", x"47", x"45",
        x"CF", x"DF", x"04", x"B0", x"09", x"52", x"0A", x"56", x"DD", x"DC", x"8F", x"7B", x"9F", x"A4", x"88", x"AA",
        x"A6", x"2D", x"F0", x"41", x"D7", x"2C", x"14", x"3F", x"BD", x"5E", x"85", x"65", x"02", x"51", x"3E", x"0B",
        x"A2", x"D6", x"94", x"1F", x"D0", x"75", x"36", x"15", x"79", x"E5", x"BE", x"9C", x"A7", x"23", x"AD", x"2B",
        x"83", x"48", x"F5", x"9A", x"67", x"31", x"2E", x"0D", x"E3", x"CE", x"DA", x"98", x"8E", x"FC", x"76", x"62");
    constant C_F3 : t_rom16 := (
        x"02DF", x"E9FD", x"5D60", x"01DD", x"A9FB", x"594C", x"6E63", x"2AB8", x"B62D", x"974E", x"0B8A", x"5395", x"1414", x"9FD7", x"C101", x"EE5C",
        x"5266", x"E469", x"76CA", x"91C7", x"6B20", x"F965", x"F88B", x"F205", x"5409", x"8F74", x"8513", x"92D0", x"CAAA", x"CCAC", x"D8A9", x"1F1D",
        x"379E", x"74AB", x"FA82", x"9BF6", x"2B44", x"C0F5", x"BD69", x"D652", x"9DB5", x"1A10", x"3B1F", x"718D", x"CEFE", x"7368", x"2041", x"2354",
        x"6080", x"16C2", x"AB83", x"9A1B", x"B145", x"8496", x"833B", x"6D6D", x"6C19", x"48AD", x"3E76", x"22AB", x"6A46", x"FEB8", x"A525", x"0DD3",
        x"5E84", x"72F9", x"CBD9", x"1EC6", x"DEFD", x"DA16", x"125F", x"38C7", x"7F4A", x"D2D8", x"E579", x"F7F2", x"0633", x"1D20", x"D083", x"F627",
        x"A6C9", x"9570", x"1BA3", x"563D", x"1CE5", x"1853", x"FB41", x"5C78", x"6360", x"30EE", x"4E7C", x"3670", x"775E", x"B8FA", x"EC46", x"7910",
        x"EBEF", x"C774", x"17A2", x"A35B", x"7860", x"DBA8", x"C365", x"0956", x"7B2A", x"B247", x"E842", x"197A", x"8EA1", x"AF57", x"6216", x"4A29",
        x"E091", x"009E", x"50BC", x"440D", x"4D87", x"ACD9", x"C9B5", x"DD6A", x"2FFF", x"BF36", x"43D2", x"315A", x"1320", x"C445", x"4274", x"B3B9",
        x"2E13", x"DF84", x"5B57", x"7A4F", x"8B1E", x"B534", x"34E3", x"BA8F", x"CD24", x"9CE5", x"3A13", x"751E", x"F3F4", x"AA04", x"8799", x"B0DB",
        x"8DF0", x"BEE8", x"C503", x"7C88", x"5837", x"57F9", x"B7B3", x"F1C1", x"0E7D", x"F00D", x"0581", x"E103", x"7EEA", x"DCC9", x"9687", x"4156",
        x"A85C", x"4799", x"40D3", x"AD5F", x"7D3D", x"327C", x"7019", x"1545", x"9E6E", x"28B7", x"49C9", x"A009", x"807E", x"EFED", x"6874", x"5A66",
        x"A464", x"61BF", x"4FFC", x"357A", x"C686", x"A748", x"101F", x"BB56", x"FD63", x"39A8", x"CF02", x"8694", x"A126", x"0A82", x"A2C6", x"8149",
        x"466B", x"B42A", x"D12E", x"3F0A", x"2701", x"98E6", x"F584", x"2CF3", x"6758", x"D95D", x"6FDD", x"FF5B", x"08AF", x"E3D7", x"82A7", x"115A",
        x"0C72", x"992A", x"0789", x"88D5", x"552E", x"D5BE", x"038E", x"3372", x"D39D", x"E283", x"C277", x"FC36", x"F4C0", x"E657", x"BC35", x"690F",
        x"931F", x"E7C7", x"5F64", x"4BE8", x"89F3", x"6536", x"D414", x"8A80", x"9471", x"3D44", x"C836", x"2DDB", x"6616", x"04BC", x"EA45", x"6445",
        x"26C0", x"5117", x"2998", x"D7FE", x"21EA", x"B93A", x"4C7A", x"0F28", x"453D", x"EDBC", x"241A", x"8CB9", x"2597", x"9050", x"3C54", x"AE82");

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_pic  is array (0 to 511) of std_logic_vector(7 downto 0);
    type t_hold is array (0 to 2047) of std_logic_vector(1 downto 0);
    type t_lut  is array (0 to 255) of std_logic_vector(1 downto 0);
    type t_ry   is array (0 to 255) of std_logic_vector(3 downto 0);
    type t_ruv  is array (0 to 255) of std_logic_vector(31 downto 0);

    signal r_pic  : t_pic  := (others => (others => '0'));   -- soft quarter-width picture (luma)
    signal r_hold : t_hold := (others => (others => '0'));   -- fold of each block of the current block row
    signal r_lut  : t_lut  := (others => (others => '0'));   -- soft level -> fold
    signal r_ry   : t_ry   := (others => (others => '0'));   -- syncs alignment
    signal r_ruv  : t_ruv  := (others => (others => '0'));   -- chroma alignment

    signal s_pq   : std_logic_vector(7 downto 0) := (others => '0');
    signal s_pqr  : std_logic_vector(7 downto 0) := (others => '0');
    signal s_hq   : std_logic_vector(1 downto 0)  := (others => '0');
    signal s_lq   : std_logic_vector(1 downto 0)  := (others => '0');
    signal s_ry_q : std_logic_vector(3 downto 0)  := (others => '0');
    signal s_ruv_q : std_logic_vector(31 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_pic  : signal is true;
    attribute no_rw_check of r_hold : signal is true;
    attribute no_rw_check of r_lut  : signal is true;
    attribute no_rw_check of r_ry   : signal is true;
    attribute no_rw_check of r_ruv  : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid     : std_logic_vector(3 downto 0) := (others => '0');
    signal s_sd      : std_logic := '0';
    signal s_varx    : unsigned(3 downto 0) := (others => '0');
    signal s_vary    : unsigned(3 downto 0) := (others => '0');
    signal s_varw    : unsigned(3 downto 0) := (others => '0');
    signal s_rate    : unsigned(2 downto 0) := (others => '0');
    signal s_vstep_x : unsigned(2 downto 0) := (others => '0');
    signal s_vstep_y : unsigned(11 downto 0) := (others => '0');
    signal s_wm1     : unsigned(10 downto 0) := to_unsigned(1919, 11);   -- active width - 1
    signal s_hw      : unsigned(10 downto 0) := (others => '0');          -- half width (pixels)
    signal s_h2      : unsigned(10 downto 0) := (others => '0');          -- half height (field lines)
    signal s_rx, s_ry : unsigned(12 downto 0) := (others => '0');         -- 4096 / pixel size
    signal s_fstep   : unsigned(3 downto 0) := (others => '0');           -- Osc phase per field

    ---------------------------------------------------------------------------
    -- Generated avid (parity-locked start, fixed-width end): aurora / cubist
    ---------------------------------------------------------------------------
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt  : unsigned(10 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Input side
    ---------------------------------------------------------------------------
    signal s1_y, s1_u, s1_v : unsigned(9 downto 0) := (others => '0');
    signal s1_hs, s1_vs, s1_fn : std_logic := '0';
    signal s2_y, s2_u, s2_v : unsigned(9 downto 0) := (others => '0');
    signal s2_hs, s2_vs, s2_fn : std_logic := '0';
    signal s_av   : std_logic_vector(35 downto 1) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';
    signal s_vx   : unsigned(12 downto 0) := (others => '0');
    signal s_vy   : unsigned(18 downto 0) := (others => '0');
    signal s_o1, s_o2 : unsigned(11 downto 0) := (others => '0');
    signal s_wp   : unsigned(7 downto 0) := (others => '0');

    -- box, soft picture
    signal s_q     : unsigned(1 downto 0) := (others => '0');
    signal s_acy  : unsigned(9 downto 0) := (others => '0');
    signal s_bx_y : unsigned(7 downto 0) := (others => '0');
    signal s_bdump : std_logic := '0';
    signal s_pra, s_pwa : unsigned(8 downto 0) := (others => '0');
    signal s_pwe   : std_logic := '0';
    signal s1_sav, s2_sav : std_logic := '0';  -- the source's own avid, beside s1_y / s2_y
    signal s_bok, s_mok   : std_logic := '0';  -- this box's last pixel was inside the source's line
    signal s_mn_m  : unsigned(7 downto 0) := (others => '1');   -- darkest / brightest soft level this field
    signal s_mx_m  : unsigned(7 downto 0) := (others => '0');
    signal s_sm_y : unsigned(7 downto 0) := (others => '0');

    -- fold of the soft picture, block grid
    signal s_cq   : unsigned(1 downto 0) := (others => '0');
    signal s_ub   : unsigned(26 downto 0) := (others => '0');
    signal s_bs   : std_logic := '0';
    signal s_cb   : unsigned(1 downto 0) := (others => '0');
    signal s_bx15 : unsigned(10 downto 0) := (others => '0');
    signal s_hwe  : std_logic := '0';
    signal s_cp, s_m17, s_m18, s_m19 : unsigned(1 downto 0) := (others => '0');

    -- fold: x per pixel (c18), y per line
    signal s_utmo, s_xa, s_bxo : unsigned(23 downto 0) := (others => '0');
    signal s_xu   : unsigned(6 downto 0) := (others => '0');
    signal s_xph  : std_logic := '0';
    signal s_v, s_vmo, s_ya, s_byo : unsigned(23 downto 0) := (others => '0');
    signal s_yv   : unsigned(6 downto 0) := (others => '0');
    signal s_yph  : std_logic := '0';
    signal s_yet, s_yec : std_logic := '0';   -- s_yv = s_ty1 / s_cfy, registered (s_yv moves once a line)
    signal s_fr   : std_logic := '0';
    -- c19 .. c21
    signal s_cmp  : std_logic := '0';
    signal s_xa19, s_ut19, s_bx19 : unsigned(23 downto 0) := (others => '0');
    signal s_xs, s_ys, s_bxs, s_bys : unsigned(23 downto 0) := (others => '0');

    -- static
    signal s_jb   : unsigned(7 downto 0) := (others => '0');
    signal s_ja   : unsigned(7 downto 0);
    signal s_jq, s_jr : std_logic_vector(7 downto 0) := (others => '0');
    signal s_cy   : unsigned(7 downto 0) := (others => '0');
    signal s_u1, s_u1b, s_u1c : unsigned(19 downto 0) := (others => '0');
    type t_d8 is array (natural range <>) of unsigned(7 downto 0);
    signal s_cyd  : t_d8(22 to 28) := (others => (others => '0'));
    signal s_cx   : unsigned(7 downto 0) := (others => '0');
    signal s_t1q, s_t1r : std_logic_vector(7 downto 0) := (others => '0');
    signal s_t2q, s_t2r : std_logic_vector(7 downto 0) := (others => '0');
    signal s_i3   : unsigned(7 downto 0) := (others => '0');
    signal s_t3q, s_h : std_logic_vector(15 downto 0) := (others => '0');
    -- fine layer: dashes a quarter of the size with their own row starts and hash chain
    signal s_cyl  : unsigned(2 downto 0) := (others => '0');
    signal s_cl1, s_cl0, s_cl9 : std_logic_vector(22 to 28) := (others => '0');
    signal s_j1   : unsigned(9 downto 0) := (others => '0');
    signal s_jf   : unsigned(7 downto 0) := (others => '0');
    signal s_cxf  : unsigned(9 downto 0) := (others => '0');
    signal s_xh1, s_xh0 : std_logic_vector(25 to 28) := (others => '0');
    signal s_qx, s_qfx : std_logic_vector(24 to 28) := (others => '0');
    signal s_q29, s_q30, s_q31 : std_logic_vector(3 downto 0) := (others => '0');
    signal s_f1q, s_f1r : std_logic_vector(7 downto 0) := (others => '0');
    signal s_f2q, s_f2r : std_logic_vector(7 downto 0) := (others => '0');
    signal s_i3f  : unsigned(7 downto 0) := (others => '0');
    signal s_f3q, s_hf : std_logic_vector(15 downto 0) := (others => '0');
    signal s_s1, s_s2, s_s3 : unsigned(1 downto 0) := (others => '0');

    -- mix
    signal s_ti   : std_logic := '0';
    signal s_yo, s_w1, s_w2, s_fy : unsigned(9 downto 0) := (others => '0');
    signal s_r0, s_r1 : unsigned(9 downto 0) := (others => '0');
    signal s_ur, s_vr : unsigned(9 downto 0) := (others => '0');
    signal s_cph, s_cph32, s_cph33, s_cph34 : std_logic := '0';
    signal s_ca   : signed(9 downto 0) := (others => '0');
    signal s_cl   : signed(13 downto 0) := (others => '0');
    signal s_ch   : signed(14 downto 0) := (others => '0');
    signal s_cm   : signed(9 downto 0) := (others => '0');
    signal s_uo, s_vo : unsigned(9 downto 0) := (others => '0');
    type t_sy is array (28 to 35) of std_logic_vector(2 downto 0);
    signal s_sy   : t_sy := (others => (others => '0'));

    ---------------------------------------------------------------------------
    -- Controls and the field sequencer
    ---------------------------------------------------------------------------
    signal s_cv   : std_logic := '0';
    signal s_nf   : unsigned(3 downto 0) := (others => '0');
    signal s_h1, s_h3 : unsigned(9 downto 0) := (others => '0');
    signal s_g2, s_g4, s_g6, s_g12 : unsigned(12 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_spd  : signed(9 downto 0) := (others => '0');
    signal s_g    : unsigned(4 downto 0) := (others => '0');
    signal s_n3   : unsigned(1 downto 0) := (others => '0');
    signal s_fcq  : unsigned(11 downto 0) := (others => '0');
    signal s_fc   : unsigned(9 downto 0) := (others => '0');

    subtype t_st is unsigned(5 downto 0);
    constant ST_IDLE : t_st := to_unsigned(0, 6);
    constant ST_MUL  : t_st := to_unsigned(1, 6);
    constant ST_W2   : t_st := to_unsigned(2, 6);
    constant ST_W1   : t_st := to_unsigned(3, 6);
    constant ST_A0   : t_st := to_unsigned(4, 6);
    constant ST_A0B  : t_st := to_unsigned(5, 6);
    constant ST_A1   : t_st := to_unsigned(6, 6);
    constant ST_A3   : t_st := to_unsigned(7, 6);
    constant ST_A6   : t_st := to_unsigned(8, 6);
    constant ST_A9   : t_st := to_unsigned(9, 6);
    constant ST_A12  : t_st := to_unsigned(10, 6);
    constant ST_A13  : t_st := to_unsigned(11, 6);
    constant ST_A14  : t_st := to_unsigned(12, 6);
    constant ST_A17  : t_st := to_unsigned(13, 6);
    constant ST_A18  : t_st := to_unsigned(14, 6);
    constant ST_A19  : t_st := to_unsigned(15, 6);
    constant ST_A20  : t_st := to_unsigned(16, 6);
    constant ST_A21  : t_st := to_unsigned(17, 6);
    constant ST_T1   : t_st := to_unsigned(18, 6);
    constant ST_T2   : t_st := to_unsigned(19, 6);
    constant ST_T3   : t_st := to_unsigned(20, 6);
    constant ST_T4   : t_st := to_unsigned(21, 6);
    constant ST_T5   : t_st := to_unsigned(22, 6);
    constant ST_T6   : t_st := to_unsigned(23, 6);
    constant ST_T7   : t_st := to_unsigned(24, 6);
    constant ST_T8   : t_st := to_unsigned(25, 6);
    constant ST_T9   : t_st := to_unsigned(26, 6);
    constant ST_T10  : t_st := to_unsigned(27, 6);
    constant ST_T11  : t_st := to_unsigned(28, 6);
    constant ST_T12  : t_st := to_unsigned(29, 6);
    constant ST_T13  : t_st := to_unsigned(30, 6);
    constant ST_T14  : t_st := to_unsigned(31, 6);
    constant ST_T15  : t_st := to_unsigned(32, 6);
    constant ST_L0   : t_st := to_unsigned(33, 6);
    constant ST_L0B  : t_st := to_unsigned(34, 6);
    constant ST_L1   : t_st := to_unsigned(35, 6);
    constant ST_L2   : t_st := to_unsigned(36, 6);
    constant ST_LA   : t_st := to_unsigned(37, 6);
    constant ST_LB   : t_st := to_unsigned(39, 6);
    constant ST_LC   : t_st := to_unsigned(40, 6);
    constant ST_DONE : t_st := to_unsigned(38, 6);

    signal s_st, s_ret : t_st := (others => '0');
    signal s_mcnt : unsigned(3 downto 0) := (others => '0');
    signal s_ma   : signed(16 downto 0) := (others => '0');
    signal s_mb   : signed(11 downto 0) := (others => '0');
    signal s_acc  : signed(17 downto 0) := (others => '0');
    signal s_lo   : std_logic_vector(11 downto 0) := (others => '0');
    signal s_r16a, s_r8a : unsigned(8 downto 0) := (others => '0');
    signal s_r16q, s_r16r : std_logic_vector(15 downto 0) := (others => '0');
    signal s_r8q, s_r8r : std_logic_vector(7 downto 0) := (others => '0');
    signal s_incx, s_incy : unsigned(15 downto 0) := (others => '0');
    signal s_wsc  : unsigned(10 downto 0) := (others => '0');
    signal s_phi  : unsigned(15 downto 0) := (others => '0');
    signal s_vel  : signed(15 downto 0) := (others => '0');
    signal s_drx, s_dry, s_ofx, s_ofy : unsigned(19 downto 0) := (others => '0');
    signal s_nofx, s_nofy : unsigned(19 downto 0) := (others => '0');
    signal s_tox, s_toy : signed(17 downto 0) := (others => '0');
    signal s_tv   : unsigned(6 downto 0) := (others => '0');
    signal s_tx1, s_ty1, s_cfx, s_cfy : unsigned(6 downto 0) := (others => '0');
    signal s_evx, s_evy : std_logic := '0';
    signal s_rm   : unsigned(10 downto 0) := (others => '0');
    signal s_u0, s_v0, s_fu0, s_fv0 : unsigned(6 downto 0) := (others => '0');
    signal s_ph0x, s_ph0y : std_logic := '0';
    signal s_xa0, s_ya0 : unsigned(23 downto 0) := (others => '0');
    signal s_yinit : std_logic := '0';
    signal s_mn_e : unsigned(7 downto 0) := (others => '0');    -- darkest / brightest, eased a quarter a field
    signal s_mx_e : unsigned(7 downto 0) := (others => '1');
    signal s_mv   : std_logic := '0';
    signal s_rng  : unsigned(7 downto 0) := (others => '0');    -- the range the thresholds spread over (>= 40)
    signal s_base : unsigned(7 downto 0) := (others => '0');    -- its bottom (Back: counted from white)
    signal s_de   : unsigned(7 downto 0) := (others => '0');    -- the folded share of it x Camera, /256
    signal s_s88  : unsigned(15 downto 0) := (others => '0');
    signal s_thr  : unsigned(18 downto 0) := (others => '0');
    signal s_k6v  : unsigned(8 downto 0) := (others => '0');
    signal s_li   : unsigned(7 downto 0) := (others => '0');
    signal s_lc   : unsigned(1 downto 0) := (others => '0');
    signal s_lwe  : std_logic := '0';
    signal s_lwa  : unsigned(7 downto 0) := (others => '0');
    signal s_lwd  : std_logic_vector(1 downto 0) := (others => '0');
    signal s_gc   : unsigned(8 downto 0) := (others => '0');

    signal s_out : t_video_stream_yuv444_30b;

begin

    ---------------------------------------------------------------------------
    -- Timing class (free running)
    ---------------------------------------------------------------------------
    p_tid : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            s_vstep_y <= f_vstep_y(s_tid);
            case to_integer(unsigned(s_tid)) is
                when 0 | 4 | 8 | 12 =>
                    s_sd <= '1'; s_varx <= "0010"; s_vstep_x <= "100";
                    s_wm1 <= to_unsigned(719, 11); s_hw <= to_unsigned(360, 11); s_rx <= to_unsigned(2048, 13);
                when 5 | 6 | 14 =>
                    s_sd <= '0'; s_varx <= "0001"; s_vstep_x <= "011";
                    s_wm1 <= to_unsigned(1279, 11); s_hw <= to_unsigned(640, 11); s_rx <= to_unsigned(2731, 13);
                when others =>
                    s_sd <= '0'; s_varx <= "0000"; s_vstep_x <= "010";
                    s_wm1 <= to_unsigned(1919, 11); s_hw <= to_unsigned(960, 11); s_rx <= to_unsigned(4096, 13);
            end case;
            case to_integer(unsigned(s_tid)) is
                when 5 | 6 | 14 => s_vary <= "0100"; s_h2 <= to_unsigned(360, 11); s_ry <= to_unsigned(2731, 13);  -- 720p
                when 1 | 2 | 10 => s_vary <= "0101"; s_h2 <= to_unsigned(270, 11); s_ry <= to_unsigned(2048, 13);  -- 1080i
                when 4          => s_vary <= "0110"; s_h2 <= to_unsigned(240, 11); s_ry <= to_unsigned(1820, 13);  -- 480p
                when 12         => s_vary <= "0111"; s_h2 <= to_unsigned(288, 11); s_ry <= to_unsigned(2185, 13);  -- 576p
                when 0          => s_vary <= "1000"; s_h2 <= to_unsigned(120, 11); s_ry <= to_unsigned(910, 13);   -- 480i
                when 8          => s_vary <= "1001"; s_h2 <= to_unsigned(144, 11); s_ry <= to_unsigned(1092, 13);  -- 576i
                when others     => s_vary <= "0011"; s_h2 <= to_unsigned(540, 11); s_ry <= to_unsigned(4096, 13);  -- 1080p
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 2 | 4 | 6 | 10 | 14 => s_varw <= "1010"; s_rate <= "000"; s_fstep <= "0100";   -- 60 fields
                when 1 | 5 | 8 | 12          => s_varw <= "1011"; s_rate <= "001"; s_fstep <= "0101";   -- 50
                when 11                      => s_varw <= "1101"; s_rate <= "011"; s_fstep <= "1010";   -- 25
                when 3 | 9                   => s_varw <= "1110"; s_rate <= "100"; s_fstep <= "1010";   -- 24
                when others                  => s_varw <= "1100"; s_rate <= "010"; s_fstep <= "1000";   -- 30
            end case;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Generated avid. It starts 3 or 4 clocks after the source's first avid
    -- rise of the line, whichever keeps the hsync -> start parity at the
    -- source's usual value (saturating vote), and ends after the timing's
    -- width (or at hsync). The encoders pair Cb / Cr by counting from hsync.
    ---------------------------------------------------------------------------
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

            if (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') then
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
    -- Input side: latch, field detect, Osc source, alignment rings
    ---------------------------------------------------------------------------
    p_in : process(clk)
        variable v_ls : std_logic;
        variable v_xp, v_yi, v_u1, v_u2 : unsigned(11 downto 0);
        variable v_t1, v_t4, v_t5 : unsigned(7 downto 0);
        variable v_t2 : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            -- data c1: input latch (U/V swapped here and again at the output)
            s1_y  <= unsigned(data_in.y);
            s1_u  <= unsigned(data_in.v);
            s1_v  <= unsigned(data_in.u);
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            s1_sav <= data_in.avid;
            s_av(1) <= g_avid;
            for i in 2 to 35 loop
                s_av(i) <= s_av(i - 1);
            end loop;

            -- vertical blanking = no active video for 1024 clocks
            s_fld <= '0';
            if s_av(1) = '1' then
                s_nav <= (others => '0');
            elsif s_nav(10) = '0' then
                s_nav <= s_nav + 1;
                if s_nav = 1023 then
                    s_fld <= '1';
                end if;
            end if;

            -- virtual coordinates (1080-line units) for the Osc source
            v_ls := g_avid and not s_av(1);
            if v_ls = '1' then
                s_vx <= (others => '0');
                if s_nav(10) = '1' then
                    s_vy <= (others => '0');
                else
                    s_vy <= s_vy + resize(s_vstep_y, 19);
                end if;
            else
                s_vx <= s_vx + resize(s_vstep_x, 13);
            end if;
            v_yi := resize(s_vy(18 downto 8), 12);
            s_o1 <= v_yi + resize(s_fc, 12);
            s_o2 <= v_yi - resize(s_fc & '0', 12);

            -- c2: the source. Osc = two sets of slow diagonal bands
            v_xp := s_vx(12 downto 1);
            v_u1 := v_xp + s_o1;
            v_u2 := v_xp - s_o2;
            if v_u1(8) = '1' then v_t1 := not v_u1(7 downto 0); else v_t1 := v_u1(7 downto 0); end if;
            if v_u2(7) = '1' then v_t2 := not v_u2(6 downto 0); else v_t2 := v_u2(6 downto 0); end if;
            if v_u2(9) = '1' then v_t4 := not v_u2(8 downto 1); else v_t4 := v_u2(8 downto 1); end if;
            if v_u1(10) = '1' then v_t5 := not v_u1(9 downto 2); else v_t5 := v_u1(9 downto 2); end if;
            if s_sw(4) = '1' then
                s2_y <= to_unsigned(64, 10) + resize(v_t1 & '0', 10) + resize(v_t2 & '0', 10);
                s2_u <= to_unsigned(256, 10) + resize(v_t4 & '0', 10);
                s2_v <= to_unsigned(256, 10) + resize(v_t5 & '0', 10);
            else
                s2_y <= s1_y;
                s2_u <= s1_u;
                s2_v <= s1_v;
            end if;
            s2_hs <= s1_hs;
            s2_sav <= s1_sav;
            s2_vs <= s1_vs;
            s2_fn <= s1_fn;

            s_wp <= s_wp + 1;
        end if;
    end process;

    p_rry : process(clk)
    begin
        if rising_edge(clk) then
            r_ry(to_integer(s_wp)) <= '0' & s2_fn & s2_vs & s2_hs;
            s_ry_q <= r_ry(to_integer(s_wp - C_N_Y));
        end if;
    end process;

    p_rruv : process(clk)
    begin
        if rising_edge(clk) then
            r_ruv(to_integer(s_wp)) <= "000000" & std_logic_vector(s2_v) & "000000" & std_logic_vector(s2_u);
            s_ruv_q <= r_ruv(to_integer(s_wp - C_N_UV));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Soft picture: box along the line, one-pole average down the screen
    ---------------------------------------------------------------------------
    p_box : process(clk)
        variable v_sy : unsigned(9 downto 0);
        variable v_a : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            -- c3: box of 4 (2 at SD); s_pra is the box being gathered
            s_bdump <= '0';
            v_sy := s_acy + resize(s2_y(9 downto 2), 10);
            if s_av(2) = '1' then
                if s_q = "11" or (s_sd = '1' and s_q(0) = '1') then
                    s_q   <= "00";
                    s_acy <= (others => '0');
                    s_bdump <= '1';
                    s_bok   <= s2_sav;
                    s_pwa <= s_pra;
                    s_pra <= s_pra + 1;
                    -- a box past the source's line end repeats the last box (no black or folded sliver
                    -- at the right edge)
                    if s2_sav = '1' then
                        if s_sd = '1' then
                            s_bx_y <= v_sy(8 downto 1);
                        else
                            s_bx_y <= v_sy(9 downto 2);
                        end if;
                    end if;
                else
                    s_q   <= s_q + 1;
                    s_acy <= v_sy;
                end if;
            else
                s_q   <= "00";
                s_acy <= (others => '0');
                s_pra <= (others => '0');
            end if;

            -- c4: average with the line above
            if s_bdump = '1' then
                v_a := resize(unsigned(s_pqr), 9) + resize(s_bx_y, 9) + 1;
                s_sm_y <= v_a(8 downto 1);
            end if;
            s_pwe <= s_bdump;
            s_mok <= s_bdump and s_bok;
            -- darkest and brightest soft level of the field, over the boxes inside the source's line
            if s_fld = '1' then
                s_mn_m <= (others => '1');
                s_mx_m <= (others => '0');
            elsif s_mok = '1' then
                if s_sm_y < s_mn_m then s_mn_m <= s_sm_y; end if;
                if s_sm_y > s_mx_m then s_mx_m <= s_sm_y; end if;
            end if;
            -- c6: the soft level's fold (table out c5)
            s_cq <= unsigned(s_lq);
        end if;
    end process;

    p_rpic : process(clk)
    begin
        if rising_edge(clk) then
            if s_pwe = '1' then
                r_pic(to_integer(s_pwa)) <= std_logic_vector(s_sm_y);
            end if;
            s_pq  <= r_pic(to_integer(s_pra));
            s_pqr <= s_pq;
        end if;
    end process;

    p_rlut : process(clk)
    begin
        if rising_edge(clk) then
            if s_lwe = '1' then
                r_lut(to_integer(s_lwa)) <= s_lwd;
            end if;
            s_lq <= r_lut(to_integer(s_sm_y));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Block grid: one fold per dash-sized block, held down the block row
    ---------------------------------------------------------------------------
    p_grid : process(clk)
        variable v_ub : unsigned(26 downto 0);
    begin
        if rising_edge(clk) then
            -- c14: block position
            if s_av(13) = '1' then
                if s_av(14) = '0' then
                    s_ub <= "00000000000" & s_jb & "00000000";
                    s_bs <= '1';
                else
                    v_ub := s_ub + resize(s_incx, 27);
                    s_ub <= v_ub;
                    s_bs <= v_ub(16) xor s_ub(16);
                end if;
            else
                s_bs <= '0';
            end if;
            -- c15: the block's fold
            if s_bs = '1' then
                s_cb <= s_cq;
            end if;
            s_bx15 <= s_ub(26 downto 16);
            s_hwe  <= s_fr and s_av(14);
            -- c16: first line of a block row writes, the others read
            if s_fr = '1' then
                s_cp <= s_cb;
            else
                s_cp <= unsigned(s_hq);
            end if;
            s_m17 <= s_cp;
            s_m18 <= s_m17;
            s_m19 <= s_m18;
        end if;
    end process;

    p_rhold : process(clk)
    begin
        if rising_edge(clk) then
            if s_hwe = '1' then
                r_hold(to_integer(s_bx15)) <= std_logic_vector(s_cb);
            end if;
            s_hq <= r_hold(to_integer(s_ub(26 downto 16)));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Fold. x: tile column u, folded accumulator xa = min(u, T-1-u) x 1/size
    -- (c18); y: the same per line, stepped after each active line has passed
    -- c21. Then the eight-fold compare (c19), the fold's choice (c20) and the
    -- dash position (c21)
    ---------------------------------------------------------------------------
    p_fold : process(clk)
        variable v_ut  : unsigned(23 downto 0);
        variable v_vm  : unsigned(23 downto 0);
        variable v_vv  : unsigned(23 downto 0);
        variable v_b   : signed(23 downto 0);
        variable v_sub : std_logic;
        variable v_x, v_y : unsigned(23 downto 0);
    begin
        if rising_edge(clk) then
            -- c18: x
            if s_av(17) = '1' then
                if s_av(18) = '0' then
                    s_utmo <= s_nofx & "0000";
                    s_bxo  <= s_nofx & "0000";
                    s_xu   <= s_u0;
                    s_xa   <= s_xa0;
                    s_xph  <= s_ph0x;
                else
                    v_ut := s_utmo + resize(s_incx, 24);
                    s_utmo <= v_ut;
                    if s_xu = s_tx1 then
                        s_xu  <= (others => '0');
                        s_xa  <= (others => '0');
                        s_xph <= '0';
                        s_bxo <= v_ut;
                    else
                        s_xu <= s_xu + 1;
                        v_b   := signed(resize(s_incx, 24));
                        v_sub := '1';
                        if s_xph = '0' then
                            if s_xu = s_cfx then
                                s_xph <= '1';
                                if s_evx = '1' then
                                    v_b := (others => '0');
                                end if;
                            else
                                v_sub := '0';
                            end if;
                        end if;
                        s_xa <= unsigned(f_addsub(signed(s_xa), v_b, v_sub));
                    end if;
                end if;
            end if;

            -- y: once a field from the sequencer, then after each active line
            if s_yinit = '1' then
                s_v   <= (others => '0');
                s_fr  <= '1';
                s_vmo <= s_nofy & "0000";
                s_byo <= s_nofy & "0000";
                s_yv  <= s_v0;
                s_ya  <= s_ya0;
                s_yph <= s_ph0y;
            elsif s_av(21) = '1' and s_av(20) = '0' then
                v_vv := s_v + resize(s_incy, 24);
                s_v  <= v_vv;
                s_fr <= v_vv(16) xor s_v(16);
                v_vm := s_vmo + resize(s_incy, 24);
                s_vmo <= v_vm;
                if s_yet = '1' then
                    s_yv  <= (others => '0');
                    s_ya  <= (others => '0');
                    s_yph <= '0';
                    s_byo <= v_vm;
                else
                    s_yv <= s_yv + 1;
                    v_b   := signed(resize(s_incy, 24));
                    v_sub := '1';
                    if s_yph = '0' then
                        if s_yec = '1' then
                            s_yph <= '1';
                            if s_evy = '1' then
                                v_b := (others => '0');
                            end if;
                        else
                            v_sub := '0';
                        end if;
                    end if;
                    s_ya <= unsigned(f_addsub(signed(s_ya), v_b, v_sub));
                end if;
            end if;

            -- the row counter's two tests, a clock ahead of the line step that uses them
            if s_yv = s_ty1 then s_yet <= '1'; else s_yet <= '0'; end if;
            if s_yv = s_cfy then s_yec <= '1'; else s_yec <= '0'; end if;

            -- c19: which fold is the larger (the eight-fold puts the larger across)
            if s_xa >= s_ya then
                s_cmp <= '1';
            else
                s_cmp <= '0';
            end if;
            s_xa19 <= s_xa;
            s_ut19 <= s_utmo;
            s_bx19 <= s_bxo;

            -- c20: the fold's choice of position and base
            case s_m19 is
                when "00" =>                         -- plain
                    s_xs  <= s_ut19;
                    s_ys  <= s_vmo;
                    s_bxs <= (others => '0');
                    s_bys <= (others => '0');
                when "01" =>                         -- one mirror, every tile its own
                    s_xs  <= s_xa19;
                    s_ys  <= s_vmo;
                    s_bxs <= s_bx19;
                    s_bys <= (others => '0');
                when others =>                       -- two mirrors / eight-fold
                    if s_m19 = "11" and s_cmp = '0' then
                        s_xs <= s_ya;
                        s_ys <= s_xa19;
                    else
                        s_xs <= s_xa19;
                        s_ys <= s_ya;
                    end if;
                    if s_sw(1) = '1' then
                        s_bxs <= s_bx19;
                        s_bys <= s_byo;
                    else
                        s_bxs <= s_nofx & "0000";
                        s_bys <= s_nofy & "0000";
                    end if;
            end case;

            -- c21: dash position (8.12)
            v_x := s_xs + s_bxs;
            v_y := s_ys + s_bys;
            s_u1  <= v_x(23 downto 4);
            s_cy  <= v_y(23 downto 16);
            s_cyl <= v_y(15 downto 13);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Static (latent v0.3.0): row starts, hash, fine layer
    ---------------------------------------------------------------------------
    s_ja <= s_cy when s_av(21) = '1' else s_v(23 downto 16);

    p_tex : process(clk)
        variable v_i  : unsigned(7 downto 0);
        variable v_cf : unsigned(9 downto 0);
        variable v_jx : unsigned(9 downto 0);
        variable v_ux : unsigned(19 downto 0);
        variable v_uf : unsigned(19 downto 0);
        variable v_lo : unsigned(7 downto 0);
        variable v_hm : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            -- the start of this row of dashes (c22, c23); in blanking, the block row's
            s_jq <= C_JIT(to_integer(s_ja));
            s_jr <= s_jq;
            if s_av(21) = '0' and s_av(23) = '0' then
                s_jb <= unsigned(s_jr);
            end if;

            s_cyd(22) <= s_cy;
            for i in 23 to 28 loop
                s_cyd(i) <= s_cyd(i - 1);
            end loop;
            -- c22, c23: the row's own start arrives
            s_u1b <= s_u1;
            s_u1c <= s_u1b;
            -- c24: dash column
            v_ux := s_u1c + resize(unsigned(s_jr) & "0000", 20);
            s_cx <= v_ux(19 downto 12);

            -- fine layer. Its rows are a quarter of a dash high; each starts at its own place (c22, c23: a small
            -- hash of the row, no table). s_q29..31 carry which quarter of the dash and which quarter of the fine
            -- dash this pixel is in
            v_cf := s_cy & s_cyl(2 downto 1);
            s_j1 <= v_cf + shift_left(v_cf, 1) + shift_left(v_cf, 3) + to_unsigned(16#155#, 10);
            v_jx := s_j1 xor shift_right(s_j1, 4);
            v_jx := v_jx + shift_left(v_jx, 5) + shift_left(v_jx, 7);
            s_jf <= v_jx(9 downto 2);
            s_cl1 <= s_cyl(2) & s_cl1(22 to 27);
            s_cl0 <= s_cyl(1) & s_cl0(22 to 27);
            s_cl9 <= s_cyl(0) & s_cl9(22 to 27);
            -- c24: fine column (10 bits) and which half of the big dash this is
            v_uf := s_u1c + shift_left(resize(s_jf, 20), 2);
            s_cxf <= v_uf(19 downto 10);
            s_xh1 <= s_cxf(9) & s_xh1(25 to 27);
            s_xh0 <= s_cxf(8) & s_xh0(25 to 27);
            s_qx  <= v_ux(11) & s_qx(24 to 27);
            s_qfx <= v_uf(9) & s_qfx(24 to 27);
            -- fine hash: column -> c26, with the row -> c28, word -> c31
            s_f1q <= C_F1(to_integer(s_cxf(7 downto 0)));
            s_f1r <= s_f1q;
            v_lo  := s_cyd(26)(5 downto 0) & s_cl1(26) & s_cl0(26);
            s_f2q <= C_F2(to_integer(unsigned(s_f1r) xor v_lo));
            s_f2r <= s_f2q;
            v_lo  := s_cyd(28)(5 downto 0) & s_cl1(28) & s_cl0(28);
            v_hm  := (others => '0');
            v_hm(7) := s_xh1(28);
            v_hm(6) := s_xh0(28);
            v_hm(5 downto 4) := s_cyd(28)(7 downto 6);
            s_i3f <= unsigned(s_f2r) xor f_rot3(v_lo) xor v_hm;
            s_f3q <= C_F3(to_integer(s_i3f));
            s_hf  <= s_f3q;
            s_q29 <= s_cl1(28) & s_qx(28) & s_cl9(28) & s_qfx(28);
            s_q30 <= s_q29;
            s_q31 <= s_q30;

            -- hash: column -> c26, with the row -> c28, dot -> c31
            s_t1q <= C_T1(to_integer(s_cx));
            s_t1r <= s_t1q;
            s_t2q <= C_T2(to_integer(unsigned(s_t1r) xor s_cyd(26)))(7 downto 0);
            s_t2r <= s_t2q;
            v_i := unsigned(s_t2r) xor f_rot3(s_cyd(28));
            s_i3  <= v_i;
            s_t3q <= C_T3(to_integer(s_i3));
            s_h   <= s_t3q;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Mix and output
    ---------------------------------------------------------------------------
    p_mix : process(clk)
        variable v_c  : unsigned(9 downto 0);
        variable v_q  : signed(18 downto 0);
        variable v_s  : unsigned(11 downto 0);
        variable v_nx, v_pv : unsigned(9 downto 0);
        variable v_d1, v_d2, v_d3 : unsigned(2 downto 0);
        variable v_fl : std_logic;
    begin
        if rising_edge(clk) then
            -- c32: the dot. Static at four sizes: the dash, its quarters, the fine dash (a quarter of the size,
            -- own grid) and the fine dash's quarters. Each of the last three flips the dot when its own 3-bit draw
            -- is under its strength (0, 1 or 2 eighths, set once a field from the size of its cells in real
            -- pixels), so every Grain setting keeps fine random detail and no large area is one colour.
            case s_q31(3 downto 2) is
                when "00"   => v_d1 := unsigned(s_h(3 downto 1));
                when "01"   => v_d1 := unsigned(s_h(6 downto 4));
                when "10"   => v_d1 := unsigned(s_h(9 downto 7));
                when others => v_d1 := unsigned(s_h(12 downto 10));
            end case;
            v_d2 := unsigned(s_hf(15 downto 13));
            case s_q31(1 downto 0) is
                when "00"   => v_d3 := s_hf(8) & unsigned(s_hf(1 downto 0));
                when "01"   => v_d3 := s_hf(9) & unsigned(s_hf(3 downto 2));
                when "10"   => v_d3 := s_hf(10) & unsigned(s_hf(5 downto 4));
                when others => v_d3 := s_hf(11) & unsigned(s_hf(7 downto 6));
            end case;
            v_fl := '0';
            if v_d1 < resize(s_s1, 3) then v_fl := not v_fl; end if;
            if v_d2 < resize(s_s2, 3) then v_fl := not v_fl; end if;
            if v_d3 < resize(s_s3, 3) then v_fl := not v_fl; end if;
            s_ti <= s_h(0) xor v_fl;
            -- c33: level
            if s_ti = '1' then
                s_yo <= s_r1;
            else
                s_yo <= s_r0;
            end if;
            -- c35: [1 2 1] / 4, the line's end pixels repeated
            s_w1 <= s_yo;
            s_w2 <= s_w1;
            if s_av(33) = '1' then v_nx := s_yo; else v_nx := s_w1; end if;
            if s_av(35) = '1' then v_pv := s_w2; else v_pv := s_w1; end if;
            v_s  := resize(v_nx, 12) + resize(s_w1 & '0', 12) + resize(v_pv, 12) + 2;
            s_fy <= v_s(11 downto 2);

            -- chroma: ring out c31; one multiplier, U on even pixels, V on odd
            s_ur <= unsigned(s_ruv_q(9 downto 0));
            s_vr <= unsigned(s_ruv_q(25 downto 16));
            if s_av(30) = '1' and s_av(31) = '1' then
                s_cph <= not s_cph;
            else
                s_cph <= '0';
            end if;
            if s_cph = '0' then v_c := s_ur; else v_c := s_vr; end if;
            s_ca    <= signed((not v_c(9)) & v_c(8 downto 0));
            s_cph32 <= s_cph;
            s_cl    <= f_mul(s_ca, s_gc(3 downto 0));
            s_ch    <= f_mul(s_ca, s_gc(8 downto 4));
            s_cph33 <= s_cph32;
            v_q     := resize(s_cl, 19) + shift_left(resize(s_ch, 19), 4);
            s_cm    <= v_q(17 downto 8);
            s_cph34 <= s_cph33;
            if s_cph34 = '0' then
                s_uo <= unsigned((not s_cm(9)) & s_cm(8 downto 0));
            else
                s_vo <= unsigned((not s_cm(9)) & s_cm(8 downto 0));
            end if;

            -- syncs: ring out
            s_sy(28) <= s_ry_q(2 downto 0);
            for i in 29 to 35 loop
                s_sy(i) <= s_sy(i - 1);
            end loop;

            -- c36: gate
            if s_av(35) = '1' then
                s_out.y <= std_logic_vector(s_fy);
                s_out.u <= std_logic_vector(s_vo);
                s_out.v <= std_logic_vector(s_uo);
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= s_av(35);
            s_out.field_n <= s_sy(35)(2);
            s_out.vsync_n <= s_sy(35)(1);
            s_out.hsync_n <= s_sy(35)(0);
        end if;
    end process;

    data_out <= s_out;

    ---------------------------------------------------------------------------
    -- Field sequencer (starts when vertical blanking is found, every field)
    --   A  knobs, scales, the field's drift (Rock: speed x cosine of a phase)
    --   T  tile size and phase, the folds' first values, Turn
    --   L  the soft level -> fold table
    ---------------------------------------------------------------------------
    p_seq : process(clk)
        variable v_k    : unsigned(9 downto 0);
        variable v_mag  : unsigned(8 downto 0);
        variable v_m9   : unsigned(8 downto 0);
        variable v_b18  : signed(17 downto 0);
        variable v_sum  : signed(17 downto 0);
        variable v_sub  : std_logic;
        variable v_p    : signed(28 downto 0);
        variable v_go   : boolean;
        variable v_ga   : signed(6 downto 0);
        variable v_t8   : unsigned(7 downto 0);
        variable v_w    : unsigned(6 downto 0);
        variable v_h3   : unsigned(11 downto 0);
        variable v_e, v_e2 : signed(8 downto 0);
        variable v_rg   : unsigned(8 downto 0);
        variable v_d8   : unsigned(7 downto 0);
        variable v_nl   : unsigned(8 downto 0);
        variable v_th   : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            s_lwe   <= '0';
            s_yinit <= '0';
            s_r16q <= C_SC(to_integer(s_r16a));
            s_r16r <= s_r16q;
            s_r8q  <= C_R8(to_integer(s_r8a));
            s_r8r  <= s_r8q;
            v_p  := s_acc(16 downto 0) & signed(s_lo);
            v_go := false;

            if s_fld = '1' then
                -- knobs. Grain and Steps hold inside +-3 counts (they follow freely for the first 15 fields);
                -- Tile, Turn, Camera and Order glide an eighth of the way a field
                v_k := unsigned(registers_in(0));
                if s_nf /= 15 or f_move(v_k, s_h1) then s_h1 <= v_k; end if;
                v_k := unsigned(registers_in(2));
                if s_nf /= 15 or f_move(v_k, s_h3) then s_h3 <= v_k; end if;
                if s_nf /= 15 then s_nf <= s_nf + 1; end if;
                if s_cv = '0' then
                    s_g2  <= unsigned(registers_in(1)) & "000";
                    s_g4  <= unsigned(registers_in(3)) & "000";
                    s_g6  <= unsigned(registers_in(5)) & "000";
                    s_g12 <= unsigned(registers_in(7)) & "000";
                else
                    s_g2  <= f_glide(unsigned(registers_in(1)), s_g2);
                    s_g4  <= f_glide(unsigned(registers_in(3)), s_g4);
                    s_g6  <= f_glide(unsigned(registers_in(5)), s_g6);
                    s_g12 <= f_glide(unsigned(registers_in(7)), s_g12);
                end if;
                s_cv  <= '1';
                s_sw  <= registers_in(6)(4 downto 0);
                -- Speed: still inside +-20 of centre, then +-245
                v_k := unsigned(registers_in(4));
                if v_k(9) = '1' then v_mag := v_k(8 downto 0); else v_mag := not v_k(8 downto 0); end if;
                if v_mag < 20 then
                    s_spd <= (others => '0');
                else
                    v_m9 := v_mag - 20;
                    if v_k(9) = '1' then
                        s_spd <= signed(resize(v_m9(8 downto 1), 10));
                    else
                        s_spd <= -signed(resize(v_m9(8 downto 1), 10));
                    end if;
                end if;
                s_fcq <= s_fcq + resize(s_fstep, 12);
                -- darkest and brightest, eased a quarter a field (the first reading is taken whole)
                if s_mx_m >= s_mn_m then
                    if s_mv = '0' then
                        s_mn_e <= s_mn_m;
                        s_mx_e <= s_mx_m;
                        s_mv   <= '1';
                    else
                        v_e  := signed('0' & s_mn_m) - signed('0' & s_mn_e);
                        v_e2 := shift_right(v_e, 2);
                        s_mn_e <= s_mn_e + unsigned(v_e2(7 downto 0));
                        v_e  := signed('0' & s_mx_m) - signed('0' & s_mx_e);
                        v_e2 := shift_right(v_e, 2);
                        s_mx_e <= s_mx_e + unsigned(v_e2(7 downto 0));
                    end if;
                end if;
                s_st  <= ST_A0;
            else
                case s_st is
                    when ST_MUL =>
                        v_b18 := (others => '0');
                        if s_mb(0) = '1' then
                            v_b18 := resize(s_ma, 18);
                        end if;
                        if s_mcnt = 0 then v_sub := s_mb(0); else v_sub := '0'; end if;
                        v_sum := f_addsub(s_acc, v_b18, v_sub);
                        s_lo  <= v_sum(0) & s_lo(11 downto 1);
                        s_acc <= shift_right(v_sum, 1);
                        s_mb  <= '0' & s_mb(11 downto 1);
                        if s_mcnt = 0 then
                            s_st <= s_ret;
                        else
                            s_mcnt <= s_mcnt - 1;
                        end if;

                    when ST_W2 =>
                        s_st <= ST_W1;
                    when ST_W1 =>
                        s_st <= s_ret;

                    when ST_A0 =>
                        s_fc <= s_fcq(11 downto 2);
                        s_g  <= s_h1(9 downto 5);
                        if s_h3 < 3 then
                            s_n3 <= s_h3(1 downto 0);
                        else
                            v_h3 := (s_h3 & "00") - resize(s_h3, 12);
                            s_n3 <= v_h3(11 downto 10);
                        end if;
                        -- tile size in 1080-line units: 24 + K2 x 73 / 1024
                        s_ma <= signed(resize(s_g2(12 downto 3), 17));
                        s_mb <= to_signed(73, 12);
                        v_go := true; s_ret <= ST_A0B;
                    when ST_A0B =>
                        s_tv <= to_unsigned(24, 7) + unsigned(v_p(16 downto 10));
                        s_st <= ST_A1;
                    when ST_A1 =>
                        -- flip strengths of the three finer layers, by the size of their cells in real pixels
                        -- (Grain step less 5 at 720p, 9 at SD): off under 1.7 pixels, 1/8 to 2.2, 2/8 to 4.1 (the
                        -- layer that reads as the static), 1/8 above (a clump inside bigger clumps)
                        v_ga := signed(resize(s_g, 7));
                        if s_varx(1) = '1' then
                            v_ga := v_ga - 9;
                        elsif s_varx(0) = '1' then
                            v_ga := v_ga - 5;
                        end if;
                        if v_ga < 7 then     s_s1 <= "00";
                        elsif v_ga < 10 then s_s1 <= "01";
                        elsif v_ga < 18 then s_s1 <= "10";
                        else                 s_s1 <= "01";
                        end if;
                        if v_ga < 15 then    s_s2 <= "00";
                        elsif v_ga < 18 then s_s2 <= "01";
                        elsif v_ga < 26 then s_s2 <= "10";
                        else                 s_s2 <= "01";
                        end if;
                        if v_ga < 24 then    s_s3 <= "00";
                        elsif v_ga < 27 then s_s3 <= "01";
                        else                 s_s3 <= "10";
                        end if;
                        s_r16a <= s_varx & s_g;
                        s_ret <= ST_A3; s_st <= ST_W2;
                    when ST_A3 =>
                        s_incx <= unsigned(s_r16r);
                        s_r16a <= s_vary & s_g;
                        s_ret <= ST_A6; s_st <= ST_W2;
                    when ST_A6 =>
                        s_incy <= unsigned(s_r16r);
                        s_r16a <= s_varw & s_g;
                        s_ret <= ST_A9; s_st <= ST_W2;
                    when ST_A9 =>
                        s_wsc  <= unsigned(s_r16r(10 downto 0));
                        s_r16a <= "111100" & s_rate;
                        s_ret <= ST_A12; s_st <= ST_W2;
                    when ST_A12 =>
                        -- phase step of Rock = speed x rate
                        s_ma <= resize(s_spd, 17);
                        s_mb <= signed('0' & s_r16r(10 downto 0));
                        v_go := true; s_ret <= ST_A13;
                    when ST_A13 =>
                        if s_sw(0) = '1' then
                            s_phi <= s_phi + unsigned(v_p(19 downto 4));
                        end if;
                        s_st <= ST_A14;
                    when ST_A14 =>
                        if s_sw(0) = '1' then
                            s_r8a <= '0' & (s_phi(15 downto 8) + 64);
                        else
                            s_r8a <= to_unsigned(64, 9);
                        end if;
                        s_ret <= ST_A17; s_st <= ST_W2;
                    when ST_A17 =>
                        -- speed x cosine (Drift: x 127/128)
                        s_mb <= resize(signed(s_r8r), 12);
                        v_go := true; s_ret <= ST_A18;
                    when ST_A18 =>
                        -- x scale -> dashes per field, 12 fraction bits
                        s_ma <= v_p(23 downto 7);
                        s_mb <= signed('0' & s_wsc);
                        v_go := true; s_ret <= ST_A19;
                    when ST_A19 =>
                        -- the drift goes along (2, 1)
                        s_vel <= v_p(19 downto 4);
                        s_ma  <= resize(v_p(19 downto 4), 17);
                        s_mb  <= to_signed(114, 12);
                        v_go := true; s_ret <= ST_A20;
                    when ST_A20 =>
                        s_drx <= unsigned(signed(s_drx) + resize(v_p(22 downto 7), 20));
                        s_mb  <= to_signed(57, 12);
                        v_go := true; s_ret <= ST_A21;
                    when ST_A21 =>
                        s_dry <= unsigned(signed(s_dry) + resize(v_p(22 downto 7), 20));
                        -- tile in real pixels across
                        s_ma <= signed(resize(s_rx, 17));
                        s_mb <= signed(resize(s_tv, 12));
                        v_go := true; s_ret <= ST_T1;

                    when ST_T1 =>
                        v_t8 := unsigned(v_p(18 downto 11)) + 1;
                        s_tx1 <= v_t8(7 downto 1) - 1;
                        s_cfx <= (v_t8(7 downto 1) - 1) srl 1;
                        s_evx <= not v_t8(1);
                        -- and in field lines down
                        s_ma <= signed(resize(s_ry, 17));
                        s_mb <= signed(resize(s_tv, 12));
                        v_go := true; s_ret <= ST_T2;
                    when ST_T2 =>
                        v_t8 := unsigned(v_p(18 downto 11)) + 1;
                        s_ty1 <= v_t8(7 downto 1) - 1;
                        s_cfy <= (v_t8(7 downto 1) - 1) srl 1;
                        s_evy <= not v_t8(1);
                        s_rm  <= s_hw;
                        s_st  <= ST_T3;
                    when ST_T3 =>
                        -- half the width mod the tile (one subtraction a clock)
                        if s_rm > resize(s_tx1, 11) then
                            s_rm <= s_rm - resize(s_tx1, 11) - 1;
                        else
                            s_st <= ST_T4;
                        end if;
                    when ST_T4 =>
                        -- the tile phase at the left edge: a tile corner at the centre
                        if s_rm = 0 then
                            s_u0 <= (others => '0');
                        else
                            s_u0 <= s_tx1 + 1 - s_rm(6 downto 0);
                        end if;
                        s_rm <= s_h2;
                        s_st <= ST_T5;
                    when ST_T5 =>
                        if s_rm > resize(s_ty1, 11) then
                            s_rm <= s_rm - resize(s_ty1, 11) - 1;
                        else
                            s_st <= ST_T6;
                        end if;
                    when ST_T6 =>
                        if s_rm = 0 then
                            s_v0 <= (others => '0');
                        else
                            s_v0 <= s_ty1 + 1 - s_rm(6 downto 0);
                        end if;
                        s_st <= ST_T7;
                    when ST_T7 =>
                        -- folded first positions min(u0, T-1-u0); which side of the centre
                        v_w := s_tx1 - s_u0;
                        if s_u0 < v_w then s_fu0 <= s_u0; else s_fu0 <= v_w; end if;
                        if s_u0 > s_cfx then s_ph0x <= '1'; else s_ph0x <= '0'; end if;
                        v_w := s_ty1 - s_v0;
                        if s_v0 < v_w then s_fv0 <= s_v0; else s_fv0 <= v_w; end if;
                        if s_v0 > s_cfy then s_ph0y <= '1'; else s_ph0y <= '0'; end if;
                        s_st <= ST_T8;
                    when ST_T8 =>
                        s_ma <= signed(resize(s_incx, 17));
                        s_mb <= signed(resize(s_fu0, 12));
                        v_go := true; s_ret <= ST_T9;
                    when ST_T9 =>
                        s_xa0 <= unsigned(v_p(23 downto 0));
                        s_ma <= signed(resize(s_incy, 17));
                        s_mb <= signed(resize(s_fv0, 12));
                        v_go := true; s_ret <= ST_T10;
                    when ST_T10 =>
                        s_ya0 <= unsigned(v_p(23 downto 0));
                        -- Turn: radius half a tile, in dash units (x 1/2)
                        s_ma <= signed(resize(s_incx, 17));
                        s_mb <= signed(resize(s_tx1, 12)) + 1;
                        v_th := s_g4(12 downto 5);
                        s_r8a <= '0' & (v_th + 64);
                        v_go := true; s_ret <= ST_T11;
                    when ST_T11 =>
                        s_ma <= v_p(22 downto 6);
                        s_mb <= resize(signed(s_r8r), 12);
                        s_r8a <= '0' & s_g4(12 downto 5);
                        v_go := true; s_ret <= ST_T12;
                    when ST_T12 =>
                        s_tox <= v_p(23 downto 6);
                        s_mb  <= resize(signed(s_r8r), 12);
                        v_go := true; s_ret <= ST_T13;
                    when ST_T13 =>
                        s_toy <= v_p(23 downto 6);
                        s_ofx <= unsigned(signed(s_drx) + resize(s_tox, 20));
                        s_st  <= ST_T14;
                    when ST_T14 =>
                        s_ofy  <= unsigned(signed(s_dry) + resize(s_toy, 20));
                        s_nofx <= (not s_ofx) + 1;
                        s_st   <= ST_T15;
                    when ST_T15 =>
                        s_nofy <= (not s_ofy) + 1;
                        -- the range the thresholds spread over: the picture's darkest .. brightest, at least 40
                        v_rg := ('0' & s_mx_e) - ('0' & s_mn_e);
                        if v_rg < 40 then
                            s_rng <= to_unsigned(40, 8);
                        else
                            s_rng <= v_rg(7 downto 0);
                        end if;
                        if s_sw(3) = '1' then
                            s_base <= not s_mx_e;                -- Back: 255 - brightest
                        else
                            s_base <= s_mn_e;
                        end if;
                        s_k6v <= resize(s_g6(12 downto 5), 9) + ("00000000" & s_g6(12));
                        -- Order: the folded share of the range, (16 + P12 x 200 / 1024) / 256
                        s_ma <= signed(resize(s_g12(12 downto 3), 17));
                        s_mb <= to_signed(200, 12);
                        v_go := true; s_ret <= ST_L0;

                    when ST_L0 =>
                        -- x Camera: Camera 0 folds nothing, the brightest fold first as it rises
                        v_d8 := to_unsigned(16, 8) + unsigned(v_p(17 downto 10));
                        s_ma <= signed(resize(v_d8, 17));
                        s_mb <= signed(resize(s_k6v, 12));
                        v_go := true; s_ret <= ST_L0B;
                    when ST_L0B =>
                        s_de <= unsigned(v_p(15 downto 8));
                        -- first threshold = base + range x (256 - share) / 256 (8.8)
                        s_ma <= signed(resize(s_rng, 17));
                        s_mb <= signed(resize(to_unsigned(256, 9) - unsigned(v_p(15 downto 8)), 12));
                        v_go := true; s_ret <= ST_LA;
                    when ST_LA =>
                        s_thr <= resize(s_base & "00000000", 19) + resize(unsigned(v_p(16 downto 0)), 19);
                        s_ma  <= signed(resize(s_rng, 17));
                        s_mb  <= signed(resize(s_de, 12));
                        v_go := true; s_ret <= ST_LB;
                    when ST_LB =>
                        -- the step between thresholds: range x share / (steps - 1)
                        s_ma <= v_p(16 downto 0);
                        case s_n3 is
                            when "00"   => s_mb <= to_signed(256, 12);
                            when "01"   => s_mb <= to_signed(128, 12);
                            when others => s_mb <= to_signed(85, 12);
                        end case;
                        v_go := true; s_ret <= ST_LC;
                    when ST_LC =>
                        s_s88 <= unsigned(v_p(23 downto 8));
                        s_lc  <= (others => '0');
                        s_li  <= (others => '0');
                        s_st  <= ST_L1;
                    when ST_L1 =>
                        -- write this level's fold (Back: the table runs from white down)
                        s_lwe <= '1';
                        if s_sw(3) = '1' then
                            s_lwa <= not s_li;
                        else
                            s_lwa <= s_li;
                        end if;
                        case s_n3 is
                            when "00"   => s_lwd <= s_lc(0) & s_lc(0);              -- plain, eight
                            when "01"   => s_lwd <= (s_lc(1) or s_lc(0)) & s_lc(1); -- plain, two, eight
                            when others => s_lwd <= std_logic_vector(s_lc);
                        end case;
                        s_st <= ST_L2;
                    when ST_L2 =>
                        -- the next level is past the threshold: one more fold step
                        v_nl := ('0' & s_li) + 1;
                        if s_de /= 0 and resize(v_nl & "00000000", 19) > s_thr and s_lc /= s_n3 + 1 then
                            s_lc  <= s_lc + 1;
                            s_thr <= s_thr + resize(s_s88, 19);
                        end if;
                        if s_li = 255 then
                            s_st <= ST_DONE;
                        else
                            s_li <= s_li + 1;
                            s_st <= ST_L1;
                        end if;

                    when ST_DONE =>
                        -- levels, the Camera's colour gain, the y fold's first line
                        if s_sw(2) = '1' then
                            s_r0 <= to_unsigned(256, 10);
                            s_r1 <= to_unsigned(704, 10);
                            s_gc <= s_k6v;
                        else
                            s_r0 <= to_unsigned(64, 10);
                            s_r1 <= to_unsigned(768, 10);
                            s_gc <= (others => '0');
                        end if;
                        s_yinit <= '1';
                        s_st <= ST_IDLE;
                    when others =>
                        null;
                end case;

                if v_go then
                    s_acc  <= (others => '0');
                    s_mcnt <= to_unsigned(11, 4);
                    s_st   <= ST_MUL;
                end if;
            end if;
        end if;
    end process;

end architecture kilim;
