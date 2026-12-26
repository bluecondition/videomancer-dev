-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Splat
-- Author:              czartroniks
--
-- An oil painting you can walk round. The picture is cut into 64 x 36 cells (48 x 36 on 4:3 SD); each gives one brush
-- stroke with the cell's mean colour, lying along the edges there, hung at a distance given by its light. Turning the view
-- slides every stroke sideways by its distance; the columns are painted from the far side to the near side, so near strokes
-- cover far ones and nothing is sorted. No frame memory: the paint is made two lines at a time, one row ahead.
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end); g_go = pixel 0 is at t3, g_avid = t4
--   p_in      input latch (U / V swapped here: inside, U is Cb and V is Cr), field start s_fld, counters
--   p_osc     the built-in picture: three smooth travelling waves, clipped into soft coloured lights
--   p_lvl     source, auto level and camera strength: s_l 0..1023 (light), s_u / s_v at t10
--   p_srv     the 2 % / 98 % points of the picture, tracked a field at a time
--   p_mu      one serial multiplier / divider (16 clocks)
--   p_ctl     once a field: level and camera strength, then a small microcoded machine (C_CODE): knob glides, the view's
--             numbers, and the table of 256 stroke shapes (angle 16, strength of direction 4, length 4), worked out in
--             vertical blanking for as long as it lasts and carried on in the next one
--   p_row     a row = two lines: bank swap, the cell row the painted row lies in, and the one that has just ended
--   p_cap     sums a cell: Y, U, V and gx^2 - gy^2, 2 gx gy, and the sum of their sizes
--   p_str     a cell row's cells -> the stroke store: light and colour eased, angle and strength a class at a time; the new
--             strokes go into other places of the store than the old ones, which stay in use until the field is over
--   p_walk    every stroke that may reach the row, far column to near, one a clock: does it?
--   p_geo     those that do, one every five clocks: place, slant, both ends, shade across
--   p_pnt     the painter: two bins (4 pixels) a clock, read - blend - write, 6 clocks deep
--   p_show    the painted bank to light and colour
--   p_out     light to luma (white 767), [1 2 1] on Y, U and V, blanking gate, U / V swapped back
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it. s_av(N) = that stage holds a pixel.
-- A bin is 2 pixels. Lengths are bins of the timing: a cell is 15 (1080), 10 (720p) or 7.5 (SD) bins wide.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture splat of program_top is

    constant C_E   : natural := 12;            -- the engine's last stage
    constant C_LAT : natural := C_E + 4;       -- data_in -> data_out, must be a multiple of 4 (TOML: processing_delay_clks)
    constant C_SAT : natural := 52;            -- colour gain in 1/32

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

    -- -255 .. 255 -> half of it, within +-63
    function f_clip(d : signed(8 downto 0)) return signed is
    begin
        if d(8 downto 7) = "00" or d(8 downto 7) = "11" then
            return d(7 downto 1);
        elsif d(8) = '1' then
            return to_signed(-63, 7);
        end if;
        return to_signed(63, 7);
    end function;

    function f_abs(d : signed(14 downto 0)) return unsigned is            -- (one's complement will do)
    begin
        return unsigned(d(13 downto 0) xor (13 downto 0 => d(14)));
    end function;

    -- 64 a turn -> 0 .. 31, straight up and down
    function f_tri(p : unsigned(5 downto 0)) return unsigned is
    begin
        return p(4 downto 0) xor (4 downto 0 => p(5));
    end function;

    -- 10 sin, 64 a turn
    function f_sin(p : unsigned(5 downto 0)) return signed is
        type t_q is array (0 to 15) of unsigned(3 downto 0);
        constant C_Q : t_q := (x"0", x"1", x"2", x"3", x"4", x"5", x"6", x"7", x"7", x"8", x"8", x"9", x"9", x"A", x"A", x"A");
        variable v : unsigned(3 downto 0);
    begin
        v := C_Q(to_integer(p(3 downto 0) xor (3 downto 0 => p(4))));
        return signed(('0' & v) xor (4 downto 0 => p(5)));
    end function;

    -- the word of a sum: 0 .. 2, then 5 .. 7 -> 3 .. 5
    function f_word(p : unsigned(2 downto 0)) return unsigned is
    begin
        case to_integer(p) is
            when 0      => return "000";
            when 1      => return "001";
            when 2      => return "010";
            when 5      => return "011";
            when 6      => return "100";
            when others => return "101";
        end case;
    end function;

    -- where a cell row lies in the store: 40 rows in a ring, b = the first one / 4 (0 .. 9)
    function f_slot(b : unsigned(3 downto 0); r : unsigned(5 downto 0)) return unsigned is
        variable s : unsigned(4 downto 0);
    begin
        s := resize(b, 5) + resize(r(5 downto 2), 5);
        if s >= 10 then
            s := s - 10;
        end if;
        return s(3 downto 0) & r(1 downto 0);
    end function;

    -- 1 / height as 7 bits and a power of 4 (as the machine makes it: 125 .. 4095)
    function f_flt(v : unsigned(15 downto 0)) return std_logic_vector is
    begin
        if v(15 downto 12) /= "0000" then
            return "11" & "0111111";
        elsif v(11) = '1' then
            return "11" & '0' & std_logic_vector(v(11 downto 6));
        elsif v(10 downto 9) /= "00" then
            return "10" & std_logic_vector(v(10 downto 4));
        elsif v(8 downto 7) /= "00" then
            return "01" & std_logic_vector(v(8 downto 2));
        end if;
        return "00" & std_logic_vector(v(6 downto 0));
    end function;

    ---------------------------------------------------------------------------
    -- Tables
    ---------------------------------------------------------------------------
    -- GEN BEGIN (tables and microcode made by a script; the listing is in the comments)
    constant C_PK : unsigned(6 downto 0) := to_unsigned(0, 7);
    constant C_PC : unsigned(6 downto 0) := to_unsigned(61, 7);
    constant C_PN : unsigned(6 downto 0) := to_unsigned(73, 7);
    -- two words an instruction, then 256 / sqrt(far), 256 (sqrt(1 + q^2) - 1), and the timings' constants (rate: by field rate)
    type t_code is array (0 to 255) of std_logic_vector(15 downto 0);
    constant C_CODE : t_code := (
        x"91F8", x"0FFF",  -- K: KNB . . .
        x"A2C0", x"1FD8",  -- HOLD H+ix acc H
        x"B300", x"1FFF",  -- STEP G+ix acc .
        x"6300", x"1FE0",  -- SUB G+ix acc G
        x"F1F8", x"2FC0",  -- CTL LOOPK
        x"EA02", x"0FFF",  -- CON RATE
        x"0118", x"1FFF",  -- MUL8 @G3 acc .
        x"50A8", x"1FD5",  -- ADD PH acc PH
        x"7118", x"0A16",  -- MIN @G3 C192 AMP
        x"0A10", x"057F",  -- MUL8 #2 PH .
        x"CDF8", x"0FFF",  -- TRS acc . .
        x"00B0", x"1FF0",  -- MUL8 AMP acc W
        x"0148", x"093F",  -- MUL8 C240 @G4 .
        x"8DF8", x"05BF",  -- MAX acc AMP .
        x"EDFC", x"0C17",  -- SGA acc W V
        x"00B8", x"05F0",  -- MUL8 V V V2
        x"0A20", x"0C14",  -- MUL8 #4 V2 T0
        x"0150", x"05FF",  -- MUL8 C295 V .
        x"6DF8", x"0531",  -- SUB acc T0 ST
        x"0A08", x"0C14",  -- MUL8 #1 V2 T0
        x"EA0A", x"0FF2",  -- CON CW . CW
        x"6178", x"053F",  -- SUB C4096 T0 .
        x"0190", x"1FF8",  -- MUL8 CW acc CS
        x"EA1A", x"0FFF",  -- CON NC1
        x"11C0", x"1FD4",  -- MUL3 CS acc T0
        x"EA3A", x"0FFF",  -- CON W2
        x"EDFD", x"2506",  -- SDA acc T0 !OXS
        x"E0F5", x"2E05",  -- SDA Z CS !OCWS
        x"0108", x"087F",  -- MUL8 @G1 @G1 .
        x"0A70", x"1FFF",  -- MUL8 #14 acc .
        x"5158", x"1FFF",  -- ADD C540 acc .
        x"0DF8", x"0C54",  -- MUL8 acc ST T0
        x"EA22", x"0FFF",  -- CON DT
        x"0DF8", x"2507",  -- MUL8 acc T0 !ODT
        x"5188", x"0B3F",  -- ADD ST C491 .
        x"0110", x"1FFF",  -- MUL8 @G2 acc .
        x"0A10", x"1FF3",  -- MUL8 #2 acc FQ
        x"0110", x"08BF",  -- MUL8 @G2 @G2 .
        x"0A08", x"1FE5",  -- MUL8 #1 acc @G5
        x"50F8", x"1FD7",  -- ADD C175 acc GQ
        x"0B20", x"083F",  -- MUL8 #36 @G0 .
        x"5168", x"1FFF",  -- ADD C563 acc .
        x"0190", x"1FF4",  -- MUL8 CW acc L1
        x"5DF8", x"0CFF",  -- ADD acc FQ .
        x"0B00", x"1FD4",  -- MUL8 #32 acc T0
        x"EA12", x"0FFF",  -- CON GMAX
        x"20A0", x"1FFF",  -- DIV0 T0 acc .
        x"7DF8", x"05D7",  -- MIN acc GQ GQ
        x"0A28", x"0C54",  -- MUL8 #5 ST T0
        x"1A20", x"097F",  -- MUL3 #4 @G5 .
        x"6150", x"1FFF",  -- SUB C295 acc .
        x"7DF8", x"09FF",  -- MIN acc C255 .
        x"6DF8", x"053F",  -- SUB acc T0 .
        x"01A0", x"1FF5",  -- MUL8 L1 acc S1
        x"0A10", x"0C53",  -- MUL8 #2 ST @TL3
        x"0170", x"1FD2",  -- MUL8 C85 acc @TL2
        x"60F0", x"1FD1",  -- SUB Z acc @TL1
        x"60F0", x"04D0",  -- SUB Z @TL3 @TL0
        x"0A58", x"0C7F",  -- MUL8 #11 ST .
        x"6B00", x"3FC8",  -- SUB #32 acc !OBASE
        x"0A30", x"2749",  -- MUL8 #6 @H5 !OPAL
        x"0660", x"0D76",  -- C: MUL8 KD+r S1 P
        x"00B8", x"1FF7",  -- MUL8 GQ acc Q
        x"F1F8", x"2FC2",  -- CTL DOTQ
        x"0600", x"0CFF",  -- MUL8 KR+r FQ .
        x"5DF8", x"05F8",  -- ADD acc GQ FAR
        x"0420", x"0D3F",  -- MUL8 KC+c L1 .
        x"01C0", x"1FF6",  -- MUL8 FAR acc P
        x"EA2A", x"0FFF",  -- CON PMAX
        x"71B0", x"1FF6",  -- MIN P acc P
        x"0440", x"0D54",  -- MUL8 KQ+c S1 T0
        x"E1C0", x"0FFF",  -- ISQ FAR . .
        x"0DF8", x"0537",  -- MUL8 acc T0 Q
        x"E883", x"0FF8",  -- N: ANG TL+rs . TH
        x"CDF8", x"0FF9",  -- TRS acc . SN
        x"D1C0", x"0FFA",  -- TRC TH . CN
        x"01B8", x"1FFC",  -- MUL8 Q acc B
        x"01B0", x"0E7B",  -- MUL8 P SN A
        x"7DF8", x"0F3E",  -- MIN acc B E
        x"81D8", x"0F3D",  -- MAX A B HI
        x"4DF8", x"0FBF",  -- DIV5 acc E .
        x"EDF9", x"0FFF",  -- HYP acc . .
        x"01E8", x"1FFF",  -- MUL8 HI acc .
        x"51E8", x"1FFE",  -- ADD HI acc E
        x"01B0", x"0EBF",  -- MUL8 P CN .
        x"11D8", x"1FFD",  -- MUL3 A acc X1
        x"01B8", x"0E7F",  -- MUL8 Q SN .
        x"11E0", x"1FFF",  -- MUL3 B acc .
        x"61E8", x"1FFF",  -- SUB X1 acc .
        x"21F0", x"3FCA",  -- DIV0 E acc !OXT
        x"11B0", x"0DFF",  -- MUL3 P Q .
        x"31F0", x"1FFF",  -- DIV2 E acc .
        x"7DF8", x"09FF",  -- MIN acc C255 .
        x"8A48", x"1FFD",  -- MAX #9 acc HH
        x"F1F8", x"2FCB",  -- CTL OHW
        x"21E8", x"298C",  -- DIV0 HH C2048 !OIH
        x"EA32", x"0FFF",  -- CON KEY
        x"21F0", x"3FC4",  -- DIV0 E acc !LOOPA
        x"EBF8", x"D6DF", x"C5CD", x"B8BE", x"ADB2", x"A4A8", x"9CA0", x"9599",
        x"8F92", x"8A8D", x"8588", x"8183", x"0000", x"0201", x"0403", x"0705",
        x"0B09", x"100D", x"1613", x"1C19", x"2420", x"2C28", x"3430", x"3E39",
        x"4742", x"524C", x"5C57", x"6762", x"0018", x"001D", x"0030", x"003A",
        x"00F0", x"00A0", x"0078", x"0078", x"FFFF", x"FFFF", x"4650", x"4650",
        x"003F", x"003F", x"002F", x"002F", x"0006", x"0004", x"0003", x"0003",
        x"01E0", x"0140", x"0096", x"0096", x"F000", x"A000", x"7800", x"7800",
        x"7800", x"5000", x"2D00", x"2D00");
    -- the sums (0 .. 383), the shape engine's words (384 ..), a sine quadrant (448 ..)
    type t_sum is array (0 to 511) of std_logic_vector(15 downto 0);
    constant C_SUM : t_sum := (
        384 => x"0076", 385 => x"00D9", 386 => x"0139", 387 => x"019C", 388 => x"001F", 389 => x"002B", 390 => x"0037", 391 => x"0043",
        392 => x"0017", 393 => x"0015", 394 => x"0012", 395 => x"0010", 396 => x"0017", 397 => x"001B", 398 => x"0020", 399 => x"0024",
        400 => x"0000", 401 => x"0000", 402 => x"0000", 403 => x"0000", 404 => x"0000", 405 => x"0000", 406 => x"0000", 407 => x"0000",
        408 => x"0000", 409 => x"0000", 410 => x"0000", 411 => x"0000", 412 => x"0000", 413 => x"0000", 414 => x"0000", 415 => x"00AF",
        416 => x"0000", 417 => x"0000", 418 => x"0000", 419 => x"0000", 420 => x"0000", 421 => x"0000", 422 => x"0800", 423 => x"00FF",
        424 => x"00C0", 425 => x"00F0", 426 => x"0127", 427 => x"021C", 428 => x"01EB", 429 => x"0233", 430 => x"0055", 431 => x"1000",
        432 => x"0000", 433 => x"0000", 434 => x"0000", 435 => x"0000", 436 => x"0000", 437 => x"0000", 438 => x"0000", 439 => x"0000",
        440 => x"0000", 441 => x"0000", 442 => x"0000", 443 => x"0000", 444 => x"0000", 445 => x"0000", 446 => x"0000", 447 => x"0000",
        448 => x"0502", 449 => x"0B08", 450 => x"110E", 451 => x"1814", 452 => x"1E1B", 453 => x"2421", 454 => x"2A27", 455 => x"302D",
        456 => x"3733", 457 => x"3D3A", 458 => x"4340", 459 => x"4946", 460 => x"4F4C", 461 => x"5552", 462 => x"5B58", 463 => x"615E",
        464 => x"6663", 465 => x"6C69", 466 => x"726F", 467 => x"7775", 468 => x"7D7A", 469 => x"8280", 470 => x"8885", 471 => x"8D8A",
        472 => x"9290", 473 => x"9795", 474 => x"9C9A", 475 => x"A19F", 476 => x"A6A4", 477 => x"ABA8", 478 => x"AFAD", 479 => x"B4B2",
        480 => x"B8B6", 481 => x"BDBA", 482 => x"C1BF", 483 => x"C5C3", 484 => x"C9C7", 485 => x"CDCB", 486 => x"D0CF", 487 => x"D4D2",
        488 => x"D7D6", 489 => x"DBD9", 490 => x"DEDC", 491 => x"E1E0", 492 => x"E4E3", 493 => x"E7E5", 494 => x"E9E8", 495 => x"ECEB",
        496 => x"EEED", 497 => x"F1EF", 498 => x"F3F2", 499 => x"F5F4", 500 => x"F6F5", 501 => x"F8F7", 502 => x"F9F9", 503 => x"FBFA",
        504 => x"FCFB", 505 => x"FDFC", 506 => x"FEFD", 507 => x"FFFE", 508 => x"FFFF", 509 => x"FFFF", 510 => x"FFFF", 511 => x"FFFF",
        others => x"0000");
    -- five colour sets of 32: luma 6, Cb 5, Cr 5 bits
    type t_set is array (0 to 255) of std_logic_vector(15 downto 0);
    constant C_SETS : t_set := (
        x"147F", x"187F", x"207E", x"247E", x"2C7D", x"345C", x"3C5C", x"445B",
        x"4C5C", x"543C", x"603D", x"683D", x"701E", x"7C1F", x"87FF", x"87C0",
        x"87C1", x"87A2", x"8382", x"8383", x"7F64", x"7F45", x"7B46", x"7767",
        x"7388", x"6FA8", x"6BC9", x"63CA", x"640A", x"644A", x"6889", x"68C9",
        x"1002", x"1402", x"1402", x"1803", x"1C03", x"23E3", x"27E4", x"2BE4",
        x"2FC5", x"33C5", x"37C6", x"3BA6", x"3FA6", x"47A6", x"4B86", x"5386",
        x"5B86", x"5F66", x"6766", x"6F65", x"7745", x"7F45", x"8745", x"9345",
        x"9B44", x"A744", x"AF44", x"BB63", x"C763", x"D362", x"DB82", x"E782",
        x"105F", x"145F", x"147F", x"187F", x"1C7E", x"207E", x"247E", x"287E",
        x"2C7D", x"349D", x"389D", x"3C9C", x"449C", x"489C", x"509C", x"589C",
        x"609C", x"689C", x"707C", x"7C7C", x"847C", x"8C7C", x"987C", x"A45C",
        x"AC5C", x"B45C", x"BC3D", x"C83E", x"D01E", x"D81F", x"E7E0", x"EFE0",
        x"181E", x"1C1E", x"241E", x"281D", x"2C1D", x"341D", x"3BFD", x"43FC",
        x"47FC", x"4FFC", x"57DC", x"5FDC", x"63DC", x"6BBC", x"6FBC", x"779D",
        x"7F7D", x"877D", x"8B5E", x"933E", x"9B3F", x"A31F", x"AAE0", x"B300",
        x"BB00", x"C320", x"C720", x"CF40", x"D740", x"DF61", x"E781", x"EF81",
        x"1060", x"1060", x"1460", x"1860", x"1881", x"1C81", x"2081", x"2481",
        x"2881", x"2CA2", x"30A2", x"34A2", x"38A3", x"3CA3", x"40A3", x"4484",
        x"4C84", x"5085", x"5485", x"5C65", x"6066", x"6866", x"7047", x"7846",
        x"8446", x"9046", x"9C45", x"A825", x"B424", x"C024", x"D023", x"DC02",
        others => (others => '0'));
    -- sqrt(1 - t^2) x 128;  t^2 x 64;  1.7 exp(-2.1 w) x 16
    type t_root is array (0 to 127) of unsigned(6 downto 0);
    constant C_ROOT : t_root := ("1111111", "1111111", "1111111", "1111111", "1111111", "1111111", "1111111", "1111111", "1111111", "1111111", "1111111", "1111111", "1111111", "1111111", "1111111", "1111111", "1111111", "1111111", "1111111", "1111111", "1111110", "1111110", "1111110", "1111110", "1111110", "1111101", "1111101", "1111101", "1111101", "1111101", "1111100", "1111100", "1111100", "1111100", "1111011", "1111011", "1111011", "1111010", "1111010", "1111010", "1111001", "1111001", "1111001", "1111000", "1111000", "1111000", "1110111", "1110111", "1110110", "1110110", "1110110", "1110101", "1110101", "1110100", "1110100", "1110011", "1110011", "1110010", "1110010", "1110001", "1110001", "1110000", "1110000", "1101111", "1101111", "1101110", "1101101", "1101101", "1101100", "1101011", "1101011", "1101010", "1101001", "1101001", "1101000", "1100111", "1100111", "1100110", "1100101", "1100100", "1100100", "1100011", "1100010", "1100001", "1100000", "1011111", "1011110", "1011101", "1011100", "1011100", "1011011", "1011010", "1011000", "1010111", "1010110", "1010101", "1010100", "1010011", "1010010", "1010001", "1001111", "1001110", "1001101", "1001011", "1001010", "1001000", "1000111", "1000101", "1000100", "1000010", "1000001", "0111111", "0111101", "0111011", "0111001", "0110111", "0110101", "0110011", "0110000", "0101110", "0101011", "0101000", "0100101", "0100010", "0011110", "0011001", "0010100", "0001011");
    type t_sq is array (0 to 63) of unsigned(5 downto 0);
    constant C_SQ : t_sq := ("000000", "000000", "000000", "000000", "000000", "000000", "000001", "000001", "000001", "000001", "000010", "000010", "000010", "000011", "000011", "000100", "000100", "000101", "000101", "000110", "000111", "000111", "001000", "001001", "001001", "001010", "001011", "001100", "001101", "001110", "001111", "010000", "010001", "010010", "010011", "010100", "010101", "010110", "010111", "011000", "011010", "011011", "011100", "011110", "011111", "100000", "100010", "100011", "100101", "100110", "101000", "101001", "101011", "101101", "101110", "110000", "110010", "110100", "110101", "110111", "111001", "111011", "111101", "111111");
    type t_fall is array (0 to 127) of unsigned(4 downto 0);
    constant C_FALL : t_fall := ("10000", "10000", "10000", "10000", "10000", "10000", "10000", "10000", "10000", "10000", "10000", "10000", "10000", "10000", "10000", "10000", "10000", "01111", "01111", "01110", "01110", "01101", "01101", "01101", "01100", "01100", "01011", "01011", "01011", "01010", "01010", "01010", "01001", "01001", "01001", "01000", "01000", "01000", "01000", "00111", "00111", "00111", "00111", "00111", "00110", "00110", "00110", "00110", "00110", "00101", "00101", "00101", "00101", "00101", "00101", "00100", "00100", "00100", "00100", "00100", "00100", "00100", "00011", "00011", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000", "00000");
    type t_jit is array (0 to 15) of signed(6 downto 0);
    -- scatter: 0.75 (i - 7.5) / 16 cell in quarter bins (1080, 720p, SD) and in 1 / 128 cell
    constant C_JH : t_jit := (to_signed(-21, 7), to_signed(-18, 7), to_signed(-15, 7), to_signed(-13, 7), to_signed(-10, 7), to_signed(-7, 7), to_signed(-4, 7), to_signed(-1, 7), to_signed(1, 7), to_signed(4, 7), to_signed(7, 7), to_signed(10, 7), to_signed(13, 7), to_signed(15, 7), to_signed(18, 7), to_signed(21, 7));
    constant C_JM : t_jit := (to_signed(-14, 7), to_signed(-12, 7), to_signed(-10, 7), to_signed(-8, 7), to_signed(-7, 7), to_signed(-5, 7), to_signed(-3, 7), to_signed(-1, 7), to_signed(1, 7), to_signed(3, 7), to_signed(5, 7), to_signed(7, 7), to_signed(8, 7), to_signed(10, 7), to_signed(12, 7), to_signed(14, 7));
    constant C_JS : t_jit := (to_signed(-11, 7), to_signed(-9, 7), to_signed(-8, 7), to_signed(-6, 7), to_signed(-5, 7), to_signed(-4, 7), to_signed(-2, 7), to_signed(-1, 7), to_signed(1, 7), to_signed(2, 7), to_signed(4, 7), to_signed(5, 7), to_signed(6, 7), to_signed(8, 7), to_signed(9, 7), to_signed(11, 7));
    constant C_JY : t_jit := (to_signed(-45, 7), to_signed(-39, 7), to_signed(-33, 7), to_signed(-27, 7), to_signed(-21, 7), to_signed(-15, 7), to_signed(-9, 7), to_signed(-3, 7), to_signed(3, 7), to_signed(9, 7), to_signed(15, 7), to_signed(21, 7), to_signed(27, 7), to_signed(33, 7), to_signed(39, 7), to_signed(45, 7));
    -- GEN END

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_2k16 is array (0 to 2047) of std_logic_vector(15 downto 0);
    type t_2k8  is array (0 to 2047) of std_logic_vector(7 downto 0);
    type t_r8   is array (0 to 511)  of std_logic_vector(7 downto 0);
    type t_5c   is array (0 to 511)  of std_logic_vector(15 downto 0);
    type t_r16  is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_r24  is array (0 to 511)  of std_logic_vector(23 downto 0);

    signal r_sa  : t_2k16 := (others => (others => '0'));   -- strokes: light 8, angle 4, strength 2, low bits of U and V
    signal r_sb  : t_2k8  := (others => (others => '0'));   -- strokes: upper 4 bits of U and V
    signal r_sc  : t_5c   := (others => (others => '0'));   -- both, the ring's rows 32 .. 39
    signal r_sd  : t_r8   := (others => (others => '0'));
    signal r_lin : t_r8   := (others => (others => '0'));   -- the light on the last line the edges were taken from
    signal r_sum : t_sum  := C_SUM;
    signal r_s1  : t_r16  := (others => (others => '0'));   -- shapes: 1 / height 9, slant 7
    signal r_s2  : t_r16  := (others => (others => '0'));   -- shapes: 1 / half width 8, half width 8
    signal r_pa, r_pb : t_r24 := (others => (others => '0'));   -- paint: Y 7 + 7, U 5, V 5 for four pixels

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_sa  : signal is true;
    attribute no_rw_check of r_sb  : signal is true;
    attribute no_rw_check of r_sc  : signal is true;
    attribute no_rw_check of r_sd  : signal is true;
    attribute no_rw_check of r_lin : signal is true;
    attribute no_rw_check of r_sum : signal is true;
    attribute no_rw_check of r_s1  : signal is true;
    attribute no_rw_check of r_s2  : signal is true;
    attribute no_rw_check of r_pa  : signal is true;
    attribute no_rw_check of r_pb  : signal is true;

    signal q_sa, q_sc : std_logic_vector(15 downto 0) := (others => '0');
    signal q_sb, q_sd, q_lin : std_logic_vector(7 downto 0) := (others => '0');
    signal q_s1, q_s2, q_rom, q_pal : std_logic_vector(15 downto 0) := (others => '0');
    signal q_sum : std_logic_vector(15 downto 0) := (others => '0');
    signal q_pa, q_pb : std_logic_vector(23 downto 0) := (others => '0');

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
    signal s_cp   : unsigned(4 downto 0)  := to_unsigned(29, 5);     -- cell width in pixels - 1
    signal s_inc  : unsigned(15 downto 0) := to_unsigned(2731, 16);  -- 45 / lines a field, 0.16
    signal s_qi   : unsigned(15 downto 0) := to_unsigned(4369, 16);  -- 36 / painted rows a field, 0.16
    signal s_ls   : unsigned(1 downto 0)  := "10";                   -- colour is taken from every (ls + 1)th line
    signal s_tl   : unsigned(2 downto 0)  := "101";                  -- edges from every (tl + 1)th
    signal s_sd   : std_logic := '0';
    signal s_wm   : unsigned(7 downto 0)  := to_unsigned(120, 8);    -- width in 16 pixels
    signal s_cn   : unsigned(5 downto 0)  := to_unsigned(63, 6);     -- the last column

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
    signal s_fy   : unsigned(21 downto 0) := (others => '0');        -- 45 rows of 65536 a picture height: the Osc's place
    signal s_rs   : std_logic_vector(3 * (C_LAT - 3) - 1 downto 0) := (others => '0');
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
    signal m_go, m_dv, m_busy : std_logic := '0';
    signal m_a    : unsigned(15 downto 0) := (others => '0');
    signal m_d, m_hi : unsigned(11 downto 0) := (others => '0');
    signal m_b, m_lo : unsigned(15 downto 0) := (others => '0');
    signal m_cnt  : unsigned(3 downto 0) := (others => '0');

    -- control sequence
    signal st     : unsigned(4 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_h6   : unsigned(9 downto 0) := to_unsigned(1023, 10);
    signal s_k6   : unsigned(8 downto 0) := to_unsigned(256, 9);     -- camera strength 0 .. 256

    -- the machine
    signal u_rdy, u_run, u_vb : std_logic := '0';
    signal u_s    : unsigned(3 downto 0) := (others => '0');
    signal u_pc   : unsigned(6 downto 0) := (others => '0');
    signal u_ra   : unsigned(7 downto 0) := (others => '0');
    signal u_i0   : std_logic_vector(15 downto 0) := (others => '0');
    signal u_i1   : std_logic_vector(13 downto 0) := (others => '0');
    signal u_acc  : unsigned(15 downto 0) := (others => '0');
    signal u_df   : signed(15 downto 0) := (others => '0');
    signal u_ix   : unsigned(2 downto 0) := (others => '0');
    signal u_cr, u_an : unsigned(3 downto 0) := (others => '0');
    signal u_s7, u_s8, u_sb : std_logic := '0';
    signal u_we, u_swe : std_logic := '0';
    signal u_adr, u_wa : unsigned(5 downto 0) := (others => '0');
    signal u_sin  : std_logic := '0';
    signal u_sh   : std_logic_vector(22 downto 0) := (others => '0');
    signal u_k    : unsigned(9 downto 0) := (others => '0');
    signal u_sp   : unsigned(15 downto 0) := (others => '0');
    signal u_p0   : std_logic := '0';                                -- paint the first row
    signal e_cws  : signed(12 downto 0) := to_signed(3840, 13);      -- column step (taken away), 1/256 bin
    signal e_xs   : unsigned(15 downto 0) := (others => '0');        -- middle of the first column, 1/64 bin
    signal e_dt   : unsigned(10 downto 0) := (others => '0');        -- slide of a stroke for the whole range of light, bins
    signal e_bas  : unsigned(4 downto 0) := (others => '0');         -- ground: share of the cell's own colour, 16 = all
    signal e_pal  : unsigned(2 downto 0) := (others => '0');
    signal e_side, e_neg, e_pap : std_logic := '0';

    -- rows
    signal q_f    : unsigned(15 downto 0) := (others => '0');
    signal q_c, q_d : unsigned(5 downto 0) := (others => '0');       -- cell row of the painted / the shown row
    signal q_1st, q_new, q_bk, q_go : std_logic := '0';
    signal q_adv  : std_logic := '0';

    -- capture
    signal c_h    : unsigned(4 downto 0) := (others => '0');
    signal c_m3   : unsigned(1 downto 0) := (others => '0');
    signal c_g, c_gp : unsigned(5 downto 0) := (others => '0');
    signal c_n    : unsigned(3 downto 0) := (others => '0');
    signal c_run, c_xc, c_end, c_wt, c_w1 : std_logic := '0';
    signal c_smp  : std_logic;
    signal c_lsc  : unsigned(1 downto 0) := (others => '0');
    signal c_ln   : unsigned(3 downto 0) := (others => '0');
    signal c_tc   : unsigned(2 downto 0) := (others => '0');
    signal c_lc, c_lt, c_t1, c_ftl : std_logic := '0';
    signal c_lp   : unsigned(9 downto 0) := (others => '0');
    signal c_s0, c_s1, c_s2, c_up : unsigned(7 downto 0) := (others => '0');
    signal c_wa   : unsigned(8 downto 0) := (others => '0');
    signal c_lwe  : std_logic := '0';
    signal c_sd, c_fd : std_logic_vector(7 downto 1) := (others => '0');
    signal c_cs   : std_logic := '0';
    signal c_dx, c_dy : signed(8 downto 0) := (others => '0');
    signal c_gx, c_gy : signed(6 downto 0) := (others => '0');
    signal c_ma, c_mb : signed(7 downto 0) := (others => '0');
    signal c_pl   : signed(11 downto 0) := (others => '0');
    signal c_ph   : signed(11 downto 0) := (others => '0');
    signal c_pr   : signed(13 downto 0) := (others => '0');
    signal c_ay   : unsigned(10 downto 0) := (others => '0');
    signal c_au, c_av : signed(10 downto 0) := (others => '0');
    signal c_e1, c_e2 : signed(16 downto 0) := (others => '0');
    signal c_et   : unsigned(15 downto 0) := (others => '0');
    signal c_px   : unsigned(2 downto 0) := (others => '0');
    signal c_pv   : std_logic := '0';
    signal c_p1, c_p2 : unsigned(2 downto 0) := (others => '0');
    signal c_v1, c_v2 : std_logic := '0';
    signal c_aq   : unsigned(15 downto 0) := (others => '0');
    signal c_wd   : unsigned(15 downto 0) := (others => '0');
    signal c_we   : std_logic := '0';
    signal c_wra  : unsigned(8 downto 0) := (others => '0');
    signal c_mx   : signed(12 downto 0);
    signal c_t0   : std_logic := '0';
    signal c_ok   : std_logic_vector(2 downto 0) := "000";

    -- the stroke store's update
    signal f_run, f_go : std_logic := '0';
    signal f_c    : unsigned(2 downto 0) := (others => '0');
    signal f_g    : unsigned(6 downto 0) := (others => '0');
    signal f_gw   : unsigned(5 downto 0) := (others => '0');
    signal f_row  : unsigned(5 downto 0) := (others => '0');
    signal f_d    : signed(8 downto 0) := (others => '0');
    signal f_st   : signed(7 downto 0) := (others => '0');
    signal f_ny   : unsigned(7 downto 0) := (others => '0');
    signal f_nu, f_nv : signed(4 downto 0) := (others => '0');
    signal f_ty, f_px, f_gx, f_p1, f_p2, f_la : unsigned(5 downto 0) := (others => '0');
    signal f_lx   : signed(4 downto 0) := (others => '0');
    signal f_e1, f_e2 : signed(14 downto 0) := (others => '0');
    signal f_a1, f_a2, f_hi, f_lo : unsigned(13 downto 0) := (others => '0');
    signal f_n    : unsigned(14 downto 0) := (others => '0');
    signal f_t    : unsigned(13 downto 0) := (others => '0');
    signal f_tq   : unsigned(15 downto 0) := (others => '0');
    signal f_t5   : unsigned(16 downto 0) := (others => '0');
    signal f_x    : signed(19 downto 0) := (others => '0');
    signal f_xt   : signed(19 downto 0) := (others => '0');
    signal f_l3   : unsigned(15 downto 0) := (others => '0');
    signal f_l5   : unsigned(16 downto 0) := (others => '0');
    signal f_n1, f_n2, f_s1, f_s2, f_sw, f_sx, f_g1, f_g2, f_g3, f_gu, f_gd : std_logic := '0';
    signal f_ao   : unsigned(3 downto 0) := (others => '0');
    signal f_co   : unsigned(1 downto 0) := (others => '0');
    signal f_dd   : unsigned(4 downto 0) := (others => '0');
    signal f_an   : unsigned(3 downto 0) := (others => '0');
    signal f_cn   : unsigned(1 downto 0) := (others => '0');
    signal f_we, f_lst, f_2nd, f_hd, f_ne : std_logic := '0';
    signal b_b, b_w : unsigned(3 downto 0) := (others => '0');       -- the ring's first row / 4, read and written
    signal w1_s, g_s6, f_s6 : unsigned(5 downto 0);
    signal f_wa   : unsigned(11 downto 0) := (others => '0');
    signal f_wda  : std_logic_vector(15 downto 0) := (others => '0');
    signal f_wdb  : std_logic_vector(7 downto 0) := (others => '0');
    signal f_hy   : unsigned(7 downto 0) := (others => '0');
    signal f_hu, f_hv : signed(4 downto 0) := (others => '0');

    -- the walk: which stroke, and whether it reaches the row
    signal w_ce, w_busy : std_logic := '0';
    signal w_act, w_ws, w_pre : std_logic := '0';
    signal w_k    : unsigned(3 downto 0) := (others => '0');
    signal w_c    : unsigned(5 downto 0) := (others => '0');
    signal w_is, w_v, w_w : std_logic_vector(8 downto 1) := (others => '0');
    signal y_ws   : std_logic := '0';
    signal y_k    : unsigned(3 downto 0) := (others => '0');
    signal y_c    : unsigned(5 downto 0) := (others => '0');
    signal y_x0   : signed(18 downto 0) := (others => '0');
    signal w1_a, w2_h, w3_h : unsigned(11 downto 0) := (others => '0');
    signal w1_rk  : signed(3 downto 0) := (others => '0');
    signal w2_hi  : std_logic := '0';
    signal w2_dy, w3_dy, w4_dy : signed(10 downto 0) := (others => '0');
    signal w3_a   : std_logic_vector(15 downto 0) := (others => '0');
    type t_wa is array (4 to 8) of std_logic_vector(15 downto 0);
    type t_wh is array (4 to 8) of std_logic_vector(8 downto 0);
    type t_wt is array (5 to 8) of std_logic_vector(6 downto 0);
    signal w_a    : t_wa := (others => (others => '0'));             -- the store's word
    signal w_h    : t_wh := (others => (others => '0'));             -- length and tone 2, distance 3, sideways 4
    signal w_t    : t_wt := (others => (others => '0'));             -- which way and how far it leans
    signal w5_m   : std_logic_vector(8 downto 0) := (others => '0');
    signal w5_dy  : unsigned(9 downto 0) := (others => '0');
    signal w5_g   : std_logic := '0';
    signal w6_e, w7_e : std_logic_vector(1 downto 0) := (others => '0');
    signal w6_ta  : signed(14 downto 0) := (others => '0');
    signal w6_tb  : signed(13 downto 0) := (others => '0');
    signal w7_t   : unsigned(16 downto 0) := (others => '0');
    signal w8_t   : unsigned(7 downto 0) := (others => '0');

    -- the stroke being worked out: seven steps, a new one every five clocks, one multiplier
    signal g_rdy, g_take, g_ws, g_w7, g_hi : std_logic := '0';
    signal g_s    : std_logic_vector(7 downto 1) := (others => '0');
    signal g_ba   : unsigned(11 downto 0) := (others => '0');
    signal g_b    : std_logic_vector(7 downto 0) := (others => '0');
    signal g_a    : std_logic_vector(15 downto 0) := (others => '0');
    signal g_h    : std_logic_vector(8 downto 0) := (others => '0');
    signal g_t    : unsigned(7 downto 0) := (others => '0');
    signal g_ln   : std_logic_vector(6 downto 0) := (others => '0');
    signal g_lb   : std_logic_vector(1 downto 0) := (others => '0');
    signal g_y    : unsigned(7 downto 0) := (others => '0');
    signal g_rt   : unsigned(6 downto 0) := (others => '0');
    signal g_t2   : unsigned(5 downto 0) := (others => '0');
    signal g_x, g_xl, g_xr : signed(13 downto 0) := (others => '0');
    signal g_mx   : signed(8 downto 0) := (others => '0');
    signal g_mb   : unsigned(10 downto 0) := (others => '0');
    signal g_m0   : signed(14 downto 0) := (others => '0');
    signal g_m1   : signed(13 downto 0) := (others => '0');
    signal g_ms   : signed(19 downto 0) := (others => '0');
    signal g_p    : signed(11 downto 0) := (others => '0');

    -- ready for the painter
    signal o_v, o_one, o_ws : std_logic := '0';
    signal o_ps, o_lm, o_p5 : signed(10 downto 0) := (others => '0');
    signal o_ue   : signed(11 downto 0) := (others => '0');
    signal o_ih   : unsigned(7 downto 0) := (others => '0');
    signal o_rt   : unsigned(6 downto 0) := (others => '0');
    signal o_t2   : unsigned(5 downto 0) := (others => '0');
    signal o_y    : unsigned(6 downto 0) := (others => '0');
    signal o_u, o_c : signed(4 downto 0) := (others => '0');

    -- the painter
    signal p_acc  : std_logic;
    signal p_on, p_fin, p_ws, p_dr, p_clr, p2_fl, p2_sg : std_logic := '0';
    signal p_ld   : std_logic_vector(5 downto 1) := (others => '0');
    signal p_dc   : unsigned(2 downto 0) := (others => '0');
    signal p_p, p_lm, p_wa : signed(10 downto 0) := (others => '0');
    signal p_ue, p1_ue, p1_uo : signed(11 downto 0) := (others => '0');
    signal p_ih   : unsigned(7 downto 0) := (others => '0');
    signal p1_t2  : unsigned(5 downto 0) := (others => '0');
    signal p2_fa  : unsigned(4 downto 0) := (others => '0');
    signal p2_y   : unsigned(6 downto 0) := (others => '0');
    signal p2_u, p2_c : signed(4 downto 0) := (others => '0');
    signal p2_we, p2_wo : unsigned(6 downto 0) := (others => '0');
    signal p3_ae, p3_ao, p3_ac : unsigned(4 downto 0) := (others => '0');
    signal p2_o, p3_o, p4_o, p5_w : std_logic_vector(23 downto 0) := (others => '0');
    signal p3_de, p3_do : signed(7 downto 0) := (others => '0');
    signal p3_du, p3_dc : signed(5 downto 0) := (others => '0');
    signal p4_ye, p4_yo : signed(12 downto 0) := (others => '0');
    signal p4_u, p4_c : signed(10 downto 0) := (others => '0');
    signal p_wv   : std_logic_vector(5 downto 1) := (others => '0');

    -- the shown bank
    signal d_x    : unsigned(10 downto 0) := (others => '0');
    signal d_s1, d_s2 : std_logic := '0';
    signal d_q    : std_logic_vector(23 downto 0) := (others => '0');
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
                when 0 | 4      => s_vc <= "11"; s_vstep <= "100"; s_wm1 <= to_unsigned(719, 11);  s_cp <= to_unsigned(14, 5);    -- 480
                when 8 | 12     => s_vc <= "10"; s_vstep <= "100"; s_wm1 <= to_unsigned(719, 11);  s_cp <= to_unsigned(14, 5);    -- 576
                when 5 | 6 | 14 => s_vc <= "01"; s_vstep <= "011"; s_wm1 <= to_unsigned(1279, 11); s_cp <= to_unsigned(19, 5);   -- 720p
                when others     => s_vc <= "00"; s_vstep <= "010"; s_wm1 <= to_unsigned(1919, 11); s_cp <= to_unsigned(29, 5);   -- 1080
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
            case s_vc is
                when "00"   => s_sd <= '0'; s_wm <= to_unsigned(120, 8); s_cn <= to_unsigned(63, 6);
                when "01"   => s_sd <= '0'; s_wm <= to_unsigned(80, 8);  s_cn <= to_unsigned(63, 6);
                when others => s_sd <= '1'; s_wm <= to_unsigned(45, 8);  s_cn <= to_unsigned(47, 6);
            end case;
            case to_integer(unsigned(s_tid)) is                                -- 36 x 65536 / rows of two lines a field
                when 0          => s_qi <= to_unsigned(19661, 16); s_ls <= "00"; s_tl <= "000";
                when 4          => s_qi <= to_unsigned(9830, 16);  s_ls <= "00"; s_tl <= "001";
                when 8          => s_qi <= to_unsigned(16384, 16); s_ls <= "00"; s_tl <= "000";
                when 12         => s_qi <= to_unsigned(8192, 16);  s_ls <= "00"; s_tl <= "001";
                when 5 | 6 | 14 => s_qi <= to_unsigned(6554, 16);  s_ls <= "01"; s_tl <= "011";
                when 1 | 2 | 10 => s_qi <= to_unsigned(8738, 16);  s_ls <= "10"; s_tl <= "010";
                when others     => s_qi <= to_unsigned(4369, 16);  s_ls <= "10"; s_tl <= "101";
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

            if s_fld = '1' then
                s_fy <= resize(s_inc(15 downto 1), 22);
            elsif s_av(7) = '1' and s_av(6) = '0' then
                s_fy <= s_fy + resize(s_inc, 22);
            end if;
            s_rs <= s_rs(s_rs'high - 3 downto 0) & s2_fn & s2_vs & s2_hs;   -- the syncs, to t(C_LAT - 1)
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
            -- the three phases at the line's start (1024 a period; the plan's row count is the height)
            v_y  := s_fy(21 downto 10);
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
            -- the light's ramp, x 1.5, clipped at 32 and 160; the wave itself stays on it as a little shading
            v_a := resize(unsigned(o_acc(9 downto 0)), 11) + resize(unsigned(o_acc(9 downto 1)), 11);
            if o_ph = 2 then
                if o_acc(10) = '1' or v_a(10 downto 5) = "000000" then     -- (the dark keeps a trace of colour)
                    o_r <= to_unsigned(32, 8);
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
            if m_go = '1' then
                m_busy <= '1';
                m_cnt  <= (others => '1');
                m_hi   <= (others => '0');
                m_lo   <= m_b;
                m_d    <= m_a(11 downto 0);
            elsif m_busy = '1' then
                m_cnt <= m_cnt - 1;
                if m_cnt = 0 then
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
    -- Once a field, in vertical blanking: the controls, the level's two bounds and its gain, the plan's first line
    ---------------------------------------------------------------------------
    p_ctl : process(clk)
        variable v_b  : unsigned(15 downto 0);
        variable v_d  : signed(16 downto 0);
        variable v_w  : std_logic_vector(15 downto 0);
        variable v_su : std_logic;
    begin
        if rising_edge(clk) then
            m_go  <= '0';
            if s_fld = '1' then
                st <= to_unsigned(1, 5);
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
                        m_a  <= resize(s_rng, 16);
                        m_b  <= to_unsigned(65472, 16);
                        m_dv <= '1';
                        m_go <= '1';
                        st   <= st + 1;
                    when 5 =>                                             -- gain x camera strength
                        if m_go = '0' and m_busy = '0' then
                            m_a  <= resize(m_lo(8 downto 0), 16);
                            m_b  <= resize(s_k6, 16);
                            m_dv <= '0';
                            m_go <= '1';
                            st   <= st + 1;
                        end if;
                    when 6 =>
                        if m_go = '0' and m_busy = '0' then
                            s_g  <= m_hi(0) & m_lo(15 downto 8);
                            m_a  <= to_unsigned(C_SAT, 16);
                            m_go <= '1';
                            st   <= st + 1;
                        end if;
                    when 7 =>
                        if m_go = '0' and m_busy = '0' then
                            s_cg <= m_lo(14 downto 8);
                            m_a  <= to_unsigned(430, 16);
                            m_go <= '1';
                            st   <= st + 1;
                        end if;
                    when 8 =>
                        if m_go = '0' and m_busy = '0' then
                            s_off <= to_unsigned(430, 9) - (m_hi(0) & m_lo(15 downto 8));
                            st    <= (others => '0');
                            u_rdy <= '1';                                 -- the shape engine may start
                        end if;
                    when others => st <= (others => '0');
                end case;
            end if;

            -------------------------------------------------------------------
            -- The machine: one instruction at a time, 12 clocks (a multiply or divide 28). Words live in the upper
            -- quarter of the sums' memory, which nothing else needs in vertical blanking.
            --   op 4 | A mode 3 | A 6 | function 3   and   output 1 | B = last result 1 | B 6 | D 6 (or which output)
            -------------------------------------------------------------------
            u_we  <= '0';
            u_swe <= '0';
            u_p0  <= '0';
            case to_integer(u_ix) is
                when 0      => u_k <= unsigned(registers_in(0));
                when 1      => u_k <= unsigned(registers_in(1));
                when 2      => u_k <= unsigned(registers_in(2));
                when 3      => u_k <= unsigned(registers_in(4));
                when 4      => u_k <= unsigned(registers_in(7));
                when others => u_k <= unsigned(registers_in(3));
            end case;
            if s_fld = '1' then
                u_vb  <= '1';
                u_rdy <= '0';
            elsif g_go = '1' then
                u_vb  <= '0';
            end if;
            if u_vb = '0' then
                u_run <= '0';
                u_s   <= (others => '0');
            elsif u_run = '0' then
                u_pc  <= (others => '0');
                u_ix  <= (others => '0');
                e_side <= s_sw(3);
                e_neg  <= s_sw(3) xor s_sw(0);
                e_pap  <= s_sw(1);
                if u_rdy = '1' and f_run = '0' and f_go = '0' then
                    u_rdy <= '0';
                    u_run <= '1';
                end if;
            else
                u_s <= u_s + 1;
                case to_integer(u_s) is
                    when 0 =>
                        u_sin <= '0';
                        u_ra  <= u_pc & '0';
                    when 1 =>
                        u_ra  <= u_pc & '1';
                    when 2 =>
                        u_i0  <= q_rom;
                    when 3 =>
                        u_i1  <= q_rom(13 downto 0);
                        case u_i0(11 downto 9) is
                            when "001"  => u_adr <= unsigned(u_i0(8 downto 6)) & u_ix;
                            when "010"  => u_adr <= unsigned(u_i0(8 downto 5)) & u_cr(3 downto 2);
                            when "011"  => u_adr <= unsigned(u_i0(8 downto 5)) & u_cr(1 downto 0);
                            when "100"  => u_adr <= unsigned(u_i0(8 downto 5)) & (u_cr(1 downto 0) xor (e_side & e_side));
                            when others => u_adr <= unsigned(u_i0(8 downto 3));
                        end case;
                        u_pc <= u_pc + 1;
                    when 4 =>
                        u_adr <= unsigned(u_i1(11 downto 6));
                    when 5 =>
                        case u_i0(11 downto 9) is
                            when "101"  => m_a <= resize(unsigned(u_i0(8 downto 3)), 16);
                            when "110"  => m_a <= u_acc;
                            when others => m_a <= unsigned(q_sum);
                        end case;
                    when 6 =>
                        v_b := unsigned(q_sum);
                        if u_i1(12) = '1' then v_b := u_acc; end if;
                        case u_i0(15 downto 12) is
                            when "0011"          => m_b <= v_b(13 downto 0) & "00";           -- DIV2
                            when "0001" | "0100" => m_b <= v_b(10 downto 0) & "00000";        -- MUL3, DIV5
                            when others          => m_b <= v_b;
                        end case;
                        if u_i0(15 downto 12) = "1110" and u_i0(2 downto 0) = "011" then      -- ANG
                            m_b <= "00000000" & u_an & "0000";
                        end if;
                    when 7 =>
                        v_su := '1';                                      -- A - B, but for ADD, ANG and half of SGA, SDA
                        if u_i0(15 downto 12) = "0101" then v_su := '0'; end if;
                        if u_i0(15 downto 12) = "1110" then
                            case u_i0(2 downto 0) is
                                when "100"  => v_su := u_s8;
                                when "101"  => v_su := e_side;
                                when others => v_su := '0';
                            end case;
                        end if;
                        v_d  := (signed(m_a) & '1') + (signed(m_b xor (15 downto 0 => v_su)) & v_su);
                        u_df <= v_d(16 downto 1);
                        m_dv <= u_i0(13) or u_i0(14);
                        if unsigned(u_i0(15 downto 12)) < 5 then
                            m_go <= '1';
                        end if;
                        if u_i0(15 downto 13) = "110" then                -- sine / cosine of A (256 = half a turn)
                            u_sin <= '1';
                            u_s7  <= m_a(7);
                            u_s8  <= m_a(8);
                            u_adr <= m_a(6 downto 1) xor (5 downto 0 => (m_a(7) xor u_i0(12)));
                        end if;
                        case u_i0(2 downto 0) is                          -- tables in the code memory
                            when "000"  =>
                                u_ra <= "1100" & m_a(9 downto 6);
                                if m_a(10) = '1' then u_ra(3 downto 0) <= "1111"; end if;
                                u_sb <= m_a(5) or m_a(10);
                                if m_a(10 downto 8) = "000" then u_ra(3 downto 0) <= "0100"; u_sb <= '0'; end if;
                            when "001"  =>
                                u_ra <= "1101" & m_a(4 downto 1);
                                if m_a(5) = '1' then u_ra(3 downto 0) <= "1111"; end if;
                                u_sb <= m_a(0) or m_a(5);
                            when others =>
                                u_ra <= "111" & unsigned(u_i0(5 downto 3)) & s_vc(1) & (s_vc(0) and not s_vc(1));
                                if u_i0(5 downto 3) = "000" then u_ra(1 downto 0) <= s_slow & s_r50; end if;
                        end case;
                        if u_i0(14) = '1' and u_i0(13) = '0' then u_sb <= m_a(0) xor m_a(7) xor u_i0(12); end if;
                    when 8 =>
                        if m_go = '1' or m_busy = '1' then
                            u_s <= u_s;
                        end if;
                    when 9 =>                                             -- bytes and words from tables, or the knob
                        if u_i0(13) = '0' then v_w := q_sum; else v_w := q_rom; end if;
                        if u_i0(13) = '1' and u_i0(1) = '1' then
                            u_sp <= unsigned(v_w);
                        elsif u_sb = '1' then
                            u_sp <= "00000000" & unsigned(v_w(15 downto 8));
                        else
                            u_sp <= "00000000" & unsigned(v_w(7 downto 0));
                        end if;
                        if u_i0(14) = '0' then u_sp <= "0000" & u_k & "00"; end if;
                    when 10 =>
                        case to_integer(unsigned(u_i0(15 downto 12))) is
                            when 0 | 1      => u_acc <= m_hi(7 downto 0) & m_lo(15 downto 8);
                            when 2 | 3 | 4  => u_acc <= m_lo;
                            when 5 | 6      => u_acc <= unsigned(u_df);
                            when 7 | 8 | 10 =>                            -- MIN, MAX, HOLD (4 counts of the knob)
                                if u_i0(15 downto 12) = "0111" then
                                    v_su := u_df(15);
                                elsif u_i0(15 downto 12) = "1000" then
                                    v_su := not u_df(15);
                                else
                                    v_su := '0';
                                    if u_df(15 downto 4) = "000000000000" or u_df(15 downto 4) = "111111111111" then v_su := '1'; end if;
                                end if;
                                if v_su = '1' then u_acc <= m_a; else u_acc <= m_b; end if;
                            when 11         =>                            -- STEP: 1/8 of the way, 1/4 at 24 .. 30 fields
                                if s_slow = '1' then u_acc <= unsigned(shift_right(u_df, 2)); else u_acc <= unsigned(shift_right(u_df, 3)); end if;
                            when 9 | 12 | 13 => u_acc <= u_sp;
                            when 14          => if u_i0(2 downto 0) < "011" then u_acc <= u_sp; else u_acc <= unsigned(u_df); end if;
                            when others     => null;                      -- a control keeps the last result
                        end case;
                    when others =>
                        u_s <= (others => '0');
                        if u_i1(13) = '0' then
                            u_wa <= unsigned(u_i1(5 downto 0));
                            if u_i0(11 downto 9) = "001" then
                                u_wa(2 downto 0) <= u_ix;
                            end if;
                            if u_i1(5 downto 0) /= "111111" then
                                u_we <= '1';
                            end if;
                        else
                            case to_integer(unsigned(u_i1(3 downto 0))) is
                                when 0 =>
                                    u_ix <= u_ix + 1;
                                    if u_ix /= 5 then u_pc <= C_PK; end if;
                                when 2 => if s_sw(2) = '1' then u_pc <= C_PN; end if;   -- dots
                                when 4 =>                                 -- a shape is ready: written while nobody reads
                                    if w_busy = '1' then
                                        u_s <= u_s;
                                    else
                                        u_swe <= '1';
                                    end if;
                                when 5  => e_cws <= signed(u_acc(12 downto 0));
                                when 6  => e_xs  <= u_acc;
                                when 7  => e_dt  <= u_acc(10 downto 0);
                                when 8  => e_bas <= u_acc(5 downto 1) and not (4 downto 0 => u_acc(15));
                                when 9  =>                                -- the view is set: paint the first row
                                    e_pal <= u_acc(6 downto 4);
                                    u_p0  <= '1';
                                when 10 => u_sh(6 downto 0)   <= u_s7 & std_logic_vector(u_acc(5 downto 0));
                                    if u_acc(15 downto 6) /= 0 then       -- a stroke wider than long (Quill low): no slant
                                        u_sh(5 downto 0) <= (others => '0');
                                    end if;
                                when 11 => u_sh(14 downto 7)  <= std_logic_vector(u_acc(7 downto 0));
                                when others => u_sh(22 downto 15) <= std_logic_vector(u_acc(7 downto 0));
                            end case;
                        end if;
                end case;
            end if;
            if u_swe = '1' then
                u_an <= u_an + 1;
                if u_an = 15 then
                    u_cr <= u_cr + 1;
                    u_pc <= C_PC;
                else
                    u_pc <= C_PN;
                end if;
                u_s <= (others => '0');
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The sums' memory: a cell row's sums, or the machine's words
    ---------------------------------------------------------------------------
    p_rsum : process(clk)
        variable v_ra : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            if f_run = '1' then
                v_ra := (f_c - 1) & f_g(5 downto 0);
            elsif u_vb = '1' then
                v_ra := "11" & u_sin & u_adr;
            else
                v_ra := f_word(c_px) & c_gp;
            end if;
            if u_vb = '1' then                        -- one write port: the word is a clock behind its strobe
                c_wra <= "110" & u_wa;
                c_wd  <= u_acc;
                c_we  <= u_we;
            else
                c_wra <= f_word(c_p2) & c_gp;
                if c_t1 = '1' then
                    c_wd <= unsigned(resize(c_mx, 16));
                else
                    c_wd <= c_aq + unsigned(resize(c_mx, 16));
                end if;
                c_we  <= c_v2;
            end if;
            if c_we = '1' then
                r_sum(to_integer(c_wra)) <= std_logic_vector(c_wd);
            end if;
            q_sum <= r_sum(to_integer(v_ra));
            c_aq  <= unsigned(q_sum);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Rows of two lines. When an even line starts, the painted bank is shown and the next row is begun.
    ---------------------------------------------------------------------------
    p_row : process(clk)
        variable v_q : unsigned(16 downto 0);
    begin
        if rising_edge(clk) then
            q_go  <= '0';
            q_adv <= '0';
            f_go  <= '0';
            q_new <= '0';
            v_q := resize(q_f, 17) + resize(s_qi, 17);
            if s_fld = '1' then
                q_f   <= '0' & s_qi(15 downto 1);
                q_c   <= (others => '0');
                q_1st <= '1';
                f_row <= q_d;                         -- the last cell row of the field
                f_go  <= '1';
            elsif u_p0 = '1' then
                q_go <= '1';
            elsif g_go = '1' and s_ln(0) = '0' then
                q_bk  <= not q_bk;
                q_d   <= q_c;
                q_1st <= '0';
                if q_1st = '1' then
                    q_new <= '1';
                elsif q_c /= q_d then
                    q_new <= '1';
                    f_go  <= '1';
                    f_row <= q_d;
                elsif f_2nd = '1' then                -- SD: the other half of its strokes, a row later
                    f_go <= '1';
                end if;
                q_f <= v_q(15 downto 0);
                if v_q(16) = '1' then
                    q_c <= q_c + 1;
                end if;
                q_go <= '1';
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Capture: 8 samples across a cell, 8 lines of them (4 on interlaced timings), each the mean of two pixels.
    -- The edges come from every sample on the lines c_lt marks: across against two samples back, down against that line's
    -- predecessor. E1 = gx^2 - gy^2, E2 = 2 gx gy, and T = |E1| + |E2| summed.
    -- c_h = the clock within a cell, 0 when the cell's first pixel is at t10.
    ---------------------------------------------------------------------------
    c_smp <= '1' when c_run = '1' and ((s_vc = "00" and c_m3 = 1 and c_h < 23) or (s_vc = "01" and c_h(0) = '1' and c_h < 16)
                                       or (s_sd = '1' and c_h(0) = '1')) else '0';

    p_rlin : process(clk)
    begin
        if rising_edge(clk) then
            if c_lwe = '1' then
                r_lin(to_integer(c_wa)) <= std_logic_vector(c_s0);
            end if;
            q_lin <= r_lin(to_integer(c_g & c_n(2 downto 0)));
            c_up  <= unsigned(q_lin);
        end if;
    end process;

    p_cap : process(clk)
        variable v_s : unsigned(10 downto 0);
        variable v_t : unsigned(15 downto 0);
        variable v_e : signed(16 downto 0);
        variable v_x : std_logic;
    begin
        if rising_edge(clk) then
            -- place
            if s_av(9) = '1' and s_av(10) = '0' then
                c_h   <= (others => '0');
                c_m3  <= (others => '0');
                c_g   <= (others => '0');
                c_n   <= (others => '0');
                c_run <= '1';
            elsif c_h = s_cp then
                c_h  <= (others => '0');
                c_m3 <= (others => '0');
                c_n  <= (others => '0');
                c_g  <= c_g + 1;
                if c_g = s_cn then
                    c_run <= '0';
                end if;
            else
                c_h <= c_h + 1;
                if c_m3 = 2 then c_m3 <= "00"; else c_m3 <= c_m3 + 1; end if;
                if c_smp = '1' then
                    c_n <= c_n + 1;
                end if;
            end if;

            -- lines
            if c_run = '1' then
                c_end <= '1';
            elsif c_h = 10 then
                c_end <= '0';
            end if;
            if s_fld = '1' then
                c_tc  <= (others => '0');
                c_ftl <= '1';
            elsif c_end = '1' and c_run = '0' and c_h = 10 then             -- once the last cell's sums are away
                c_w1 <= c_wt;
                if c_w1 = '1' then
                    c_wt <= '0';
                    c_w1 <= '0';
                end if;
                if c_wt = '1' then
                    null;
                elsif c_lsc = s_ls then
                    c_lsc <= (others => '0');
                    if c_ln(3) = '0' then c_ln <= c_ln + 1; end if;
                else
                    c_lsc <= c_lsc + 1;
                end if;
                if c_tc = s_tl then c_tc <= (others => '0'); else c_tc <= c_tc + 1; end if;
                if c_lt = '1' and c_wt = '0' then
                    c_ftl <= '0';
                    c_t0  <= '0';
                end if;
            end if;
            if q_new = '1' then
                c_lsc <= (others => '0');
                c_ln  <= (others => '0');
                c_t0  <= '1';
                c_wt  <= s_sd;                        -- SD: a cell row's sums leave out its first two lines (see p_str)
                c_w1  <= '0';
            end if;
            c_lc <= '0';
            if c_lsc = 0 and c_wt = '0' and c_ln(3) = '0' and (s_il = '0' or c_ln(2) = '0') then c_lc <= '1'; end if;
            c_lt <= '0';
            if c_tc = 0 then c_lt <= '1'; end if;

            -- S: the sample
            c_lp <= s_l;
            v_s  := resize(s_l, 11) + resize(c_lp, 11);
            if c_smp = '1' then
                c_s0 <= v_s(10 downto 3);
                c_s1 <= c_s0;
                c_s2 <= c_s1;
                c_ok <= c_ok(1 downto 0) & '1';
            elsif s_av(10) = '0' then
                c_ok <= "000";
            end if;
            v_x := '0';
            if s_sd = '1' and c_run = '1' and c_h = 12 then v_x := '1'; end if;      -- SD: the eighth one counts double
            c_cs  <= c_smp or v_x;
            c_sd  <= c_sd(6 downto 1) & c_smp;
            if c_n = 0 then
                c_fd(1) <= c_smp;
            else
                c_fd(1) <= '0';
            end if;
            c_fd(7 downto 2) <= c_fd(6 downto 1);
            c_wa  <= c_g & c_n(2 downto 0);
            c_lwe <= c_smp and c_lt;

            -- S + 1, S + 2: colour sums, slopes
            if c_cs = '1' then
                if c_fd(1) = '1' then
                    c_ay <= resize(c_s0, 11);
                    c_au <= resize(s_u(9 downto 2), 11);
                else
                    c_ay <= c_ay + resize(c_s0, 11);
                    c_au <= c_au + resize(s_u(9 downto 2), 11);
                end if;
            end if;
            c_xc <= c_cs;
            if c_xc = '1' then
                if c_fd(2) = '1' then
                    c_av <= resize(s_v(9 downto 2), 11);
                else
                    c_av <= c_av + resize(s_v(9 downto 2), 11);
                end if;
            end if;
            c_dx <= signed(resize(c_s0, 9)) - signed(resize(c_s2, 9));
            c_dy <= signed(resize(c_s0, 9)) - signed(resize(c_up, 9));
            if c_ok(2) = '0' then                                       -- (nothing left of the picture)
                c_dx <= (others => '0');
            end if;
            if c_ftl = '1' then
                c_dy <= (others => '0');
            end if;
            if c_sd(2) = '1' then
                c_gx <= f_clip(c_dx);
                c_gy <= f_clip(c_dy);
            end if;
            -- S + 3 .. S + 7: the two products through one multiplier, and their sums
            if c_sd(3) = '1' then
                c_ma <= resize(c_gx, 8) - resize(c_gy, 8);
                c_mb <= resize(c_gx, 8) + resize(c_gy, 8);
            else
                c_ma <= resize(c_gx, 8);
                c_mb <= c_gy & '0';
            end if;
            c_pl <= f_mul(c_ma, unsigned(c_mb(3 downto 0)));
            if c_mb(7) = '1' then
                c_ph <= resize(f_mul(c_ma, unsigned(c_mb(6 downto 4))), 12) - shift_left(resize(c_ma, 12), 3);
            else
                c_ph <= resize(f_mul(c_ma, unsigned(c_mb(6 downto 4))), 12);
            end if;
            c_pr <= resize(c_pl, 14) + shift_left(resize(c_ph, 14), 4);
            if c_sd(6) = '1' then
                if c_fd(6) = '1' then v_e := (others => '0'); else v_e := c_e1; end if;
                c_e1 <= v_e + resize(c_pr, 17);
            end if;
            if c_sd(7) = '1' then
                if c_fd(7) = '1' then v_e := (others => '0'); else v_e := c_e2; end if;
                c_e2 <= v_e + resize(c_pr, 17);
            end if;
            if c_sd(6) = '1' or c_sd(7) = '1' then
                if c_fd(6) = '1' then v_t := (others => '0'); else v_t := c_et; end if;
                c_et <= v_t + unsigned(resize(c_pr(12 downto 0) xor (12 downto 0 => c_pr(13)), 16) and to_signed(8191, 16));
            end if;

            -- a cell's six sums on their way to the memory, one a clock
            if (s_vc = "00" and c_h = 21) or (s_vc = "01" and c_h = 14) or (s_sd = '1' and c_h = 12) then
                c_px <= (others => '0');
                c_pv <= c_run;
                c_gp <= c_g;
            elsif c_px /= 7 then
                c_px <= c_px + 1;
            else
                c_pv <= '0';
            end if;
            c_p1 <= c_px;
            c_p2 <= c_p1;
            c_v1 <= c_pv;
            c_v2 <= '0';
            if c_v1 = '1' then
                if c_p1 < 3 then
                    c_v2 <= c_lc;
                elsif c_p1 > 4 then
                    c_v2 <= c_lt and not c_wt;
                end if;
            end if;
            if c_p1 < 3 then
                c_t1 <= '0';
                if c_ln = 0 then c_t1 <= '1'; end if;
            else
                c_t1 <= c_t0;
            end if;
        end if;
    end process;

    with to_integer(c_p2) select c_mx <=
        signed(resize(c_ay, 13))               when 0,
        resize(c_au, 13)                    when 1,
        resize(c_av, 13)                    when 2,
        c_e1(16 downto 4)                   when 5,
        c_e2(16 downto 4)                   when 6,
        signed(resize(c_et(15 downto 4), 13))     when others;

    ---------------------------------------------------------------------------
    -- A cell row has ended: its sums become 64 strokes, 8 clocks each, during the first line below it, before that line
    -- writes the same places. Light and colour move a quarter of the way; the angle and the strength one class a field,
    -- and only when clearly past the border. Where the picture has no edges a slow field of curves gives the angle.
    ---------------------------------------------------------------------------
    f_s6 <= f_slot(b_w, f_row);

    p_str : process(clk)
        variable v_m  : signed(8 downto 0);
        variable v_o  : signed(8 downto 0);
        variable v_b  : signed(8 downto 0);
        variable v_u, v_f : unsigned(4 downto 0);
        variable v_u3 : unsigned(2 downto 0);
        variable v_t  : unsigned(1 downto 0);
        variable v_n  : std_logic_vector(3 downto 0);
        variable v_r5 : unsigned(4 downto 0);
    begin
        if rising_edge(clk) then
            -- The new strokes go four rows further back in the ring, over old ones the painter is done with; the walk changes
            -- over between two fields, so that no stroke is ever half old and half new.
            if b_b = 0 then b_w <= to_unsigned(9, 4); else b_w <= b_b - 1; end if;
            if s_fld = '1' then
                f_2nd <= '0';
                f_lst <= '1';
            elsif f_lst = '1' and f_run = '0' and f_go = '0' then
                f_lst <= '0';
                b_b   <= b_w;
            end if;

            f_c <= f_c + 1;
            if f_go = '1' then
                f_run <= '1';
                f_c   <= (others => '0');
                f_g   <= (others => '0');
                f_ne  <= '0';
                f_hd  <= s_sd and not f_lst;          -- SD has few clocks a row: 24 cells now, 24 with the next row
                if f_2nd = '1' then
                    f_g <= to_unsigned(24, 7);
                    f_hd <= '0';
                end if;
                f_2nd <= '0';
            elsif f_run = '1' and f_c = 7 then
                f_ne <= '1';
                f_g  <= f_g + 1;
                if f_g(6) = '1' or f_g = resize(s_cn, 7) + 1 then
                    f_run <= '0';
                elsif f_hd = '1' and f_g = 24 then
                    f_run <= '0';
                    f_2nd <= '1';
                end if;
            end if;

            -- light and colour: new mean - stored
            if s_il = '1' then v_m := signed('0' & c_aq(12 downto 5)); else v_m := signed('0' & c_aq(13 downto 6)); end if;
            if f_c = 3 then
                v_o := signed('0' & w3_a(15 downto 8));
            else
                v_m(8) := v_m(7);
                if v_m(7) = '0' and v_m(6 downto 3) = "1111" then v_m(2 downto 0) := "000"; end if;
                if f_c = 4 then
                    v_o := signed(std_logic_vector'(g_b(7) & g_b(7 downto 4) & w3_a(1) & "000"));
                else
                    v_o := signed(std_logic_vector'(g_b(3) & g_b(3 downto 0) & w3_a(0) & "000"));
                end if;
            end if;
            f_d <= v_m - v_o;
            if f_c /= 4 then                                              -- the bias: chroma 5 or 10,
                v_n := (not f_d(8)) & f_d(8) & (not f_d(8)) & f_d(8);
            elsif s_slow = '1' then                                       -- light (f_d is the light's then) 0 or 1,
                v_n := "000" & not f_d(8);
            else                                                          -- or 1 or 2
                v_n := "00" & (not f_d(8)) & f_d(8);
            end if;
            v_b := f_d + signed(std_logic_vector'("00000" & v_n));
            if f_c /= 4 then
                f_st <= resize(shift_right(v_b, 4), 8);
            elsif s_slow = '1' then
                f_st <= resize(shift_right(v_b, 1), 8);
            else
                f_st <= resize(shift_right(v_b, 2), 8);
            end if;
            if f_c = 5 then
                f_ny <= unsigned(w3_a(15 downto 8)) + unsigned(f_st);
            end if;
            if f_c = 6 then
                f_nu <= signed(std_logic_vector'(g_b(7 downto 4) & w3_a(1))) + f_st(4 downto 0);
            end if;
            if f_c = 7 then
                f_nv <= signed(std_logic_vector'(g_b(3 downto 0) & w3_a(0))) + f_st(4 downto 0);
            end if;

            -- the field of curves: an angle that wanders over the picture
            case to_integer(f_c) is
                when 0 =>
                    f_ty <= shift_left(f_row, 1) - shift_right(f_row, 2);
                    f_px <= shift_left(f_row, 1) + 16;
                    f_gx <= f_g(5 downto 0) + shift_right(f_g(5 downto 0), 2);
                when 1 =>
                    f_p1 <= f_gx + resize(f_tri(f_ty), 6);
                    f_p2 <= f_px - shift_right(f_g(5 downto 0), 1);
                when 2 =>
                    f_p2 <= f_p2 + (w2_h(3 downto 1) xor w2_h(10 downto 8));
                when 3 =>
                    v_r5 := f_tri(f_p1);
                    f_la <= resize(v_r5, 6) + resize(v_r5(4 downto 1), 6);
                when 4 =>
                    f_la <= f_la + resize(f_tri(f_p2), 6);
                when 5 =>
                    f_lx <= f_sin(f_la + 40);
                when others =>
                    f_lx <= f_sin(f_la + 24);
            end case;

            -- the two edge sums, and T
            if f_c = 6 then f_e1 <= resize(signed(c_aq(15 downto 2)), 15) + resize(f_lx, 15); end if;
            if f_c = 7 then
                f_e2 <= resize(signed(c_aq(15 downto 2)), 15) + resize(f_lx, 15);
                f_a1 <= f_abs(f_e1);
                f_n1 <= f_e1(14);
            end if;
            if f_c = 0 then
                f_a2 <= f_abs(f_e2);
                f_n2 <= f_e2(14);
                f_t  <= c_aq(15 downto 2) + 28;
            end if;
            if f_c = 1 then
                f_sw <= '0';
                if f_a2 > f_a1 then f_sw <= '1'; end if;
                f_n  <= resize(f_a1, 15) + resize(f_a2, 15);
            end if;
            if f_c = 2 then
                if f_sw = '1' then f_hi <= f_a2; f_lo <= f_a1; else f_hi <= f_a1; f_lo <= f_a2; end if;
                f_s1 <= f_n1;
                f_s2 <= f_n2;
                f_sx <= f_sw;
                f_ao <= unsigned(w3_a(7 downto 4));
                f_co <= unsigned(w3_a(3 downto 2));
                case w3_a(3 downto 2) is                                  -- strength x T
                    when "00"   => f_tq <= (others => '0');
                    when "01"   => f_tq <= resize(f_t, 16);
                    when "10"   => f_tq <= shift_left(resize(f_t, 16), 1);
                    when others => f_tq <= resize(f_t, 16) + shift_left(resize(f_t, 16), 1);
                end case;
            end if;
            if f_c = 3 then
                f_l3 <= resize(f_lo, 16) + shift_left(resize(f_lo, 16), 1);
                f_l5 <= resize(f_lo, 17) + shift_left(resize(f_lo, 17), 2);
                f_t5 <= resize(f_t, 17) + shift_left(resize(f_t, 17), 2);
                f_x  <= signed(resize(f_n & "0000", 20)) - signed(resize(f_tq & "00", 20));
            end if;
            if f_c = 4 then
                f_g1 <= '0'; if f_l5 > f_hi then f_g1 <= '1'; end if;
                f_g2 <= '0'; if f_l5(16 downto 1) > f_hi then f_g2 <= '1'; end if;
                f_g3 <= '0'; if f_l3(15 downto 1) > f_hi then f_g3 <= '1'; end if;
                f_gu <= '0'; if f_x > signed(resize(f_t5, 20)) then f_gu <= '1'; end if;
                f_xt <= f_x + signed(resize(f_t, 20));
            end if;
            if f_c = 5 then
                f_gd <= f_xt(19);
                v_t := "00";
                if f_g3 = '1' then v_t := "11"; elsif f_g2 = '1' then v_t := "10"; elsif f_g1 = '1' then v_t := "01"; end if;
                v_u3 := '0' & v_t;
                if f_sx = '1' then v_u3 := not v_u3; end if;
                v_u := "00" & v_u3;
                case std_logic_vector'(f_s2 & f_s1) is
                    when "00"   => v_f := v_u;
                    when "01"   => v_f := "01" & not v_u3;
                    when "11"   => v_f := "10" & v_u3;
                    when others => v_f := "11" & not v_u3;
                end case;
                f_dd <= v_f + 18 - (f_ao & '0');
            end if;
            if f_c = 6 then
                f_an <= f_ao;
                if f_dd(4 downto 2) /= "000" then
                    if f_dd < 18 then f_an <= f_ao + 1; else f_an <= f_ao - 1; end if;
                end if;
                f_cn <= f_co;
                if f_gu = '1' and f_co /= 3 then
                    f_cn <= f_co + 1;
                elsif f_gd = '1' and f_co /= 0 then
                    f_cn <= f_co - 1;
                end if;
            end if;
            -- write: the cell before the one being read
            f_we <= '0';
            if f_c = 7 then
                f_gw <= f_g(5 downto 0);
                f_wa <= f_s6 & f_gw;
                if f_run = '1' and f_ne = '1' then
                    f_we <= '1';
                end if;
            end if;
            if f_c = 7 then
                f_wda <= std_logic_vector(f_hy) & std_logic_vector(f_an) & std_logic_vector(f_cn) & f_hu(0) & f_hv(0);
                f_wdb <= std_logic_vector(f_hu(4 downto 1)) & std_logic_vector(f_hv(4 downto 1));
            end if;
            if f_c = 0 then                                               -- light and colour are ready one cell earlier
                f_hy <= f_ny;
                f_hu <= f_nu;
                f_hv <= f_nv;
            end if;
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- The stroke store and the shapes
    ---------------------------------------------------------------------------
    w1_s <= f_slot(b_b, w1_a(11 downto 6));
    g_s6 <= f_slot(b_b, g_ba(11 downto 6));

    p_rsa : process(clk)
    begin
        if rising_edge(clk) then
            if f_we = '1' and f_wa(11) = '0' then
                r_sa(to_integer(f_wa(10 downto 0))) <= f_wda;
            end if;
            if w_ce = '1' then
                q_sa <= r_sa(to_integer(w1_s(4 downto 0) & w1_a(5 downto 0)));
            end if;
        end if;
    end process;

    p_rsc : process(clk)
    begin
        if rising_edge(clk) then
            if f_we = '1' and f_wa(11) = '1' then
                r_sc(to_integer(f_wa(8 downto 0))) <= f_wda;
            end if;
            if w_ce = '1' then
                q_sc <= r_sc(to_integer(w1_s(2 downto 0) & w1_a(5 downto 0)));
            end if;
        end if;
    end process;

    p_rsb : process(clk)
    begin
        if rising_edge(clk) then
            if f_we = '1' and f_wa(11) = '0' then
                r_sb(to_integer(f_wa(10 downto 0))) <= f_wdb;
            end if;
            q_sb <= r_sb(to_integer(g_s6(4 downto 0) & g_ba(5 downto 0)));
        end if;
    end process;

    p_rsd : process(clk)
    begin
        if rising_edge(clk) then
            if f_we = '1' and f_wa(11) = '1' then
                r_sd(to_integer(f_wa(8 downto 0))) <= f_wdb;
            end if;
            q_sd <= r_sd(to_integer(g_s6(2 downto 0) & g_ba(5 downto 0)));
        end if;
    end process;

    p_rs1 : process(clk)
    begin
        if rising_edge(clk) then
            if u_swe = '1' then
                r_s1(to_integer(u_an & u_cr)) <= f_flt(u_acc) & u_sh(6 downto 0);
            end if;
            if w_ce = '1' then
                q_s1 <= r_s1(to_integer(unsigned(w3_a(7 downto 2)) & (w3_h(9 downto 8) xor w3_h(5 downto 4))));
            end if;
        end if;
    end process;

    p_rs2 : process(clk)
    begin
        if rising_edge(clk) then
            if u_swe = '1' then
                r_s2(to_integer(u_an & u_cr)) <= u_sh(22 downto 7);
            end if;
            q_s2 <= r_s2(to_integer(unsigned(g_a(7 downto 2)) & unsigned(g_h(8 downto 7))));
        end if;
    end process;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            q_rom <= C_CODE(to_integer(u_ra));
        end if;
    end process;

    p_pal : process(clk)
    begin
        if rising_edge(clk) then
            q_pal <= C_SETS(to_integer((e_pal - 1) & g_y(7 downto 3)));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The walk: columns from the far side to the near one, and in each the cell rows that can reach the painted row.
    -- With the view nearly head-on a first round lays each cell's flat colour as ground. One stroke a clock; the pipe
    -- waits (w_ce) while the stroke at its end reaches the row and cannot be taken yet.
    --   w1 address   w2 store   w3 word, hash   w4 height from the middle, shape   w5 its size   w6, w7 times 1 / height
    --   w8 t = 256 at the stroke's upper and lower end
    ---------------------------------------------------------------------------
    w_ce   <= (not w_v(8)) or g_rdy;
    g_take <= w_v(8) and g_rdy;

    p_walk : process(clk)
        variable v_r  : unsigned(3 downto 0);
        variable v_gy : signed(6 downto 0);
        variable v_a, v_h : unsigned(11 downto 0);
        variable v_ovf : std_logic;
    begin
        if rising_edge(clk) then
            if s_sd = '1' then v_r := to_unsigned(3, 4); else v_r := to_unsigned(4, 4); end if;
            w_busy <= w_pre or w_act or q_go or u_p0;
            if w_v /= "00000000" or g_s /= "0000000" then w_busy <= '1'; end if;

            if w_ce = '1' then
                w_is <= w_is(7 downto 1) & w_act;
                w_v(8 downto 2) <= w_v(7 downto 1);
                w_w  <= w_w(7 downto 1) & w_ws;
                if w_act = '1' then
                    if w_ws = '1' or w_k = shift_left(v_r, 1) then
                        w_k <= (others => '0');
                        if e_side = '0' then w_c <= w_c - 1; else w_c <= w_c + 1; end if;
                        if (e_side = '0' and w_c = 0) or (e_side = '1' and w_c = s_cn) then
                            w_ws  <= '0';
                            w_act <= w_ws;
                            if e_side = '0' then w_c <= s_cn; else w_c <= (others => '0'); end if;
                        end if;
                    else
                        w_k <= w_k + 1;
                    end if;
                end if;
                if w_ws = '1' then
                    v_gy  := signed('0' & q_c);
                else
                    v_gy  := signed('0' & q_c) + signed(resize(w_k, 7)) - signed(resize(v_r, 7));
                end if;
                w1_rk  <= signed(v_r) - signed(w_k);
                w_v(1) <= '0';
                if w_act = '1' and v_gy(6) = '0' and unsigned(v_gy(5 downto 0)) < 36 then
                    w_v(1) <= '1';
                end if;
                if f_run = '1' then
                    w1_a <= f_row & f_g(5 downto 0);
                else
                    w1_a <= unsigned(v_gy(5 downto 0)) & w_c;
                end if;

                -- w2 .. w4: the word; a hash of the place scatters the strokes
                w2_hi <= w1_s(5);
                w2_dy <= (w1_rk & signed(q_f(15 downto 9))) - 64;
                w2_h  <= w1_a + rotate_left(w1_a, 8) + 1293;
                if w2_hi = '1' then w3_a <= q_sc; else w3_a <= q_sa; end if;
                w3_dy <= w2_dy;
                v_a   := w2_h xor rotate_left(w2_h, 5);
                w3_h  <= v_a + rotate_left(v_a, 10) + 1980;
                v_h   := w3_h xor rotate_left(w3_h, 4);
                w4_dy <= w3_dy - resize(C_JY(to_integer(v_h(7 downto 4))), 11);
                w_a(4) <= w3_a;
                w_h(4) <= std_logic_vector(v_h(9 downto 8)) & std_logic_vector(v_h(11 downto 9) xor v_h(2 downto 0)) & std_logic_vector(v_h(3 downto 0));
                for i in 5 to 8 loop
                    w_a(i) <= w_a(i - 1);
                    w_h(i) <= w_h(i - 1);
                end loop;

                -- w5 .. w8: t = height / half height
                w5_m   <= q_s1(15 downto 7);
                w_t(5) <= q_s1(6 downto 0);
                w5_dy  <= unsigned(w4_dy(9 downto 0)) xor (9 downto 0 => w4_dy(10));
                w5_g   <= w4_dy(10);
                w6_e   <= w5_m(8 downto 7);
                w_t(6) <= (w_t(5)(6) xor w5_g) & w_t(5)(5 downto 0);      -- which way it lies
                w6_ta  <= f_mul(signed('0' & w5_dy), unsigned(w5_m(3 downto 0)));
                w6_tb  <= f_mul(signed('0' & w5_dy), unsigned(w5_m(6 downto 4)));
                w7_t   <= unsigned(resize(w6_ta, 17)) + unsigned(shift_left(resize(w6_tb, 17), 4));
                w7_e   <= w6_e;
                w_t(7) <= w_t(6);
                w_t(8) <= w_t(7);
                v_ovf := w7_t(16);
                case w7_e is
                    when "00"   => w8_t <= w7_t(15 downto 8);
                    when "01"   => w8_t <= w7_t(13 downto 6);
                        if w7_t(15 downto 14) /= "00" then v_ovf := '1'; end if;
                    when "10"   => w8_t <= w7_t(11 downto 4);
                        if w7_t(15 downto 12) /= "0000" then v_ovf := '1'; end if;
                    when others => w8_t <= w7_t(9 downto 2);
                        if w7_t(15 downto 10) /= "000000" then v_ovf := '1'; end if;
                end case;
                if w_w(7) = '1' then
                    w8_t <= (others => '0');
                elsif v_ovf = '1' then
                    w_v(8) <= '0';
                end if;

                -- the same walk for the stroke at the end: its place and the address of its colour
                if w_is(8) = '1' then
                    if y_ws = '1' or y_k = shift_left(v_r, 1) then
                        y_k  <= (others => '0');
                        y_x0 <= y_x0 - e_cws;
                        if e_side = '0' then y_c <= y_c - 1; else y_c <= y_c + 1; end if;
                        if (e_side = '0' and y_c = 0) or (e_side = '1' and y_c = s_cn) then
                            y_ws <= '0';
                            y_x0 <= signed(std_logic_vector'('0' & std_logic_vector(e_xs) & "00"));
                            if e_side = '0' then y_c <= s_cn; else y_c <= (others => '0'); end if;
                        end if;
                    else
                        y_k <= y_k + 1;
                    end if;
                end if;
            end if;

            -- a new row: drop what is left of the last one; the store's update goes first
            if q_go = '1' then
                w_pre <= '1';
                w_act <= '0';
                w_is  <= (others => '0');
                w_v   <= (others => '0');
            elsif w_pre = '1' and f_run = '0' then
                w_pre <= '0';
                w_act <= '1';
                w_ws  <= '0';
                y_ws  <= '0';
                if e_bas /= 0 then
                    w_ws <= '1';
                    y_ws <= '1';
                end if;
                w_k  <= (others => '0');
                y_k  <= (others => '0');
                y_x0 <= signed(std_logic_vector'('0' & std_logic_vector(e_xs) & "00"));
                if e_side = '0' then w_c <= s_cn; y_c <= s_cn; else w_c <= (others => '0'); y_c <= (others => '0'); end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- One stroke's cut through the row, in seven steps: its middle (place + scatter + distance x turn + lean x t), its half
    -- length (half width x sqrt(1 - t^2)), both ends, and u = place across / half width, 512 = the end, at the first bin.
    ---------------------------------------------------------------------------
    p_geo : process(clk)
        variable v_r  : unsigned(3 downto 0);
        variable v_gy : signed(6 downto 0);
        variable v_z  : signed(8 downto 0);
        variable v_op : signed(13 downto 0);
        variable v_hw : unsigned(7 downto 0);
        variable v_y  : unsigned(7 downto 0);
        variable v_i4 : integer range 0 to 15;
        variable v_ws : signed(10 downto 0);
        variable v_u  : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            if s_sd = '1' then v_r := to_unsigned(3, 4); else v_r := to_unsigned(4, 4); end if;
            g_rdy <= '0';
            if g_take = '0' and g_s(3 downto 1) = "000" and (g_s(7 downto 4) = "0000" or o_v = '0') then
                g_rdy <= '1';
            end if;
            g_s(5 downto 1) <= g_s(4 downto 1) & g_take;
            g_s(7) <= '0';
            if g_s(5) = '1' then
                g_s(6) <= '1';
            elsif o_v = '0' and p_ld(1) = '0' then                        -- the painter has read the stroke before
                g_s(6) <= '0';
                g_s(7) <= g_s(6);
            end if;

            -- taken
            if y_ws = '1' then
                v_gy := signed('0' & q_c);
            else
                v_gy := signed('0' & q_c) + signed(resize(y_k, 7)) - signed(resize(v_r, 7));
            end if;
            if f_run = '1' then
                g_ba <= f_row & f_g(5 downto 0);
            elsif g_take = '1' then
                g_ba <= unsigned(v_gy(5 downto 0)) & y_c;
            end if;
            g_hi <= g_s6(5);
            if g_hi = '1' then g_b <= q_sd; else g_b <= q_sb; end if;
            if g_take = '1' then
                g_ws <= w_w(8);
                g_a  <= w_a(8);
                g_h  <= w_h(8);
                g_t  <= w8_t;
                g_ln <= w_t(8);
            end if;

            -- the multiplier: distance x turn, t x lean, sqrt(1 - t^2) x half width
            v_z := signed(std_logic_vector'((not w_a(8)(15)) & (not w_a(8)(15)) & w_a(8)(14 downto 8))) xor (8 downto 0 => e_neg);
            v_z := v_z + signed(resize(signed(std_logic_vector'((not w_h(8)(6)) & w_h(8)(5 downto 4) & '1')), 9));
            if g_s(1) = '1' then
                g_mx <= signed('0' & g_t);
                g_mb <= "00000" & unsigned(g_ln(5 downto 0));
            elsif g_s(2) = '1' then
                g_mx <= resize(signed('0' & g_rt), 9);
                g_mb <= "000" & unsigned(q_s2(7 downto 0));
            else
                g_mx <= v_z;
                g_mb <= e_dt;
            end if;
            g_m0 <= f_mul(g_mx, g_mb(5 downto 0));
            g_m1 <= f_mul(g_mx, g_mb(10 downto 6));
            g_ms <= resize(g_m0, 20) + shift_left(resize(g_m1, 20), 6);

            -- 1: tone (strokes differ a little), and the curves of t
            if g_s(1) = '1' then
                v_y := (others => '0');
                case g_h(8 downto 7) is
                    when "11"   => v_y := shift_right(unsigned(g_a(15 downto 8)), 3);
                    when "10"   => v_y := shift_right(unsigned(g_a(15 downto 8)), 4);
                    when others => null;
                end case;
                g_y  <= unsigned(g_a(15 downto 8)) - v_y;
                g_lb <= g_a(1 downto 0);
                g_rt <= C_ROOT(to_integer(g_t(7 downto 1)));
                g_t2 <= C_SQ(to_integer(g_t(7 downto 2)));
            end if;

            -- the middle, in quarter bins
            if g_s(1) = '1' then
                v_i4 := to_integer(unsigned(g_h(3 downto 0)));
                case s_vc is
                    when "00"   => v_op := resize(C_JH(v_i4), 14);
                    when "01"   => v_op := resize(C_JM(v_i4), 14);
                    when others => v_op := resize(C_JS(v_i4), 14);
                end case;
            else
                v_op := g_ms(19 downto 6) xor (13 downto 0 => (g_s(4) and g_ln(6)));
            end if;
            if g_take = '1' then
                g_x <= resize(y_x0(18 downto 6), 14);
            elsif g_ws = '0' and (g_s(1) = '1' or g_s(3) = '1' or g_s(4) = '1') then
                g_x <= g_x + v_op;
            end if;

            -- both ends
            if g_ws = '1' then                                            -- the ground: half a cell
                case s_vc is
                    when "00"   => v_hw := to_unsigned(30, 8);
                    when "01"   => v_hw := to_unsigned(20, 8);
                    when others => v_hw := to_unsigned(15, 8);
                end case;
            else
                v_hw := unsigned(g_ms(14 downto 7));
            end if;
            if g_s(5) = '1' then
                g_xl <= g_x - signed(resize(v_hw, 14));
                g_xr <= g_x + signed(resize(v_hw, 14));
                g_w7 <= g_ws;                                             -- (the next stroke may be in by step 7)
            end if;
            g_p <= f_mul(signed('0' & q_s2(15 downto 8)), unsigned(g_xl(2 downto 0)));

            -- 6, 7: to the painter
            if p_acc = '1' then
                o_v <= '0';
            end if;
            if g_s(7) = '1' then
                o_v <= '1';
                if g_xr(13) = '1' or (g_xl(13) = '0' and unsigned(g_xl(12 downto 5)) >= s_wm) then
                    o_v <= '0';
                end if;
                o_ps  <= g_xl(13 downto 3);
                v_ws  := (0 => not g_w7, others => '1');                  -- -1, or -2 for the ground
                o_lm  <= g_xr(13 downto 3) + v_ws;
                o_one <= '0';
                if g_xl(13 downto 3) = g_xr(13 downto 3) and g_w7 = '0' then
                    o_one <= '1';
                end if;
                o_ws  <= g_w7;
                v_u   := resize(o_rt & "00", 11) + resize(unsigned(g_p(10 downto 2)), 11);
                o_ue  <= signed(std_logic_vector'('1' & std_logic_vector(not v_u)));
                o_p5  <= g_xl(13 downto 3) + 5;
            end if;
            if g_s(6) = '1' and o_v = '0' and p_ld(1) = '0' then
                o_rt  <= g_rt;
                o_ih  <= unsigned(q_s2(15 downto 8));
                o_t2  <= g_t2;
                if e_pal = 0 then
                    o_y <= g_y(7 downto 1);
                    o_u <= signed(std_logic_vector'(g_b(7 downto 4) & g_lb(1)));
                    o_c <= signed(std_logic_vector'(g_b(3 downto 0) & g_lb(0)));
                else
                    o_y <= unsigned(q_pal(15 downto 10)) & q_pal(15);
                    o_u <= signed(q_pal(9 downto 5));
                    o_c <= signed(q_pal(4 downto 0));
                end if;
            end if;
            if q_go = '1' then
                g_s <= (others => '0');
                o_v <= '0';
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The painter. A row starts with the ground laid over the whole bank. A stroke may start when every pair it will read
    -- has been written: five clocks after the stroke before passed its first pair, or once the pipe has run dry.
    --   p read   p1 u of both bins   p2 u^2 + t^2, old   p3 share a (16 = all), new - old   p4 product   p5 sum, then written
    ---------------------------------------------------------------------------
    p_acc <= '1' when o_v = '1' and p_ld(4 downto 1) = "0000" and (p_on = '0' or p_fin = '1')
                      and (p_dr = '1' or (p_ws = '1' and o_ws = '1') or (p_ws = '0' and p_p >= o_p5)) else '0';

    p_rp : process(clk)
        variable v_a : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            if q_bk = '0' then v_a := unsigned(p_p(8 downto 0)); else v_a := d_x(10 downto 2); end if;
            if p_wv(5) = '1' and q_bk = '0' then
                r_pa(to_integer(unsigned(p_wa(8 downto 0)))) <= p5_w;
            end if;
            q_pa <= r_pa(to_integer(v_a));
            if q_bk = '1' then v_a := unsigned(p_p(8 downto 0)); else v_a := d_x(10 downto 2); end if;
            if p_wv(5) = '1' and q_bk = '1' then
                r_pb(to_integer(unsigned(p_wa(8 downto 0)))) <= p5_w;
            end if;
            q_pb <= r_pb(to_integer(v_a));
        end if;
    end process;

    p_pnt : process(clk)
        variable v_ae, v_ao : unsigned(4 downto 0);
        variable v_wb, v_wn : signed(10 downto 0);

        -- (u / 512)^2 + t^2, 64 = the edge
        function f_edge(u : signed(11 downto 0); t : unsigned(5 downto 0)) return unsigned is
            variable a : unsigned(5 downto 0);
        begin
            if u(11 downto 9) /= "000" and u(11 downto 9) /= "111" then
                return "1111111";
            end if;
            a := unsigned(u(8 downto 3)) xor (5 downto 0 => u(11));
            return resize(C_SQ(to_integer(a)), 7) + resize(t, 7);
        end function;

        function f_mix(o : signed; p : signed) return signed is           -- o + p / 16, rounded
            variable s : signed(o'length downto 0);
        begin
            s := (o & '1') + (p(o'length + 3 downto 4) & p(3));
            return s(o'length downto 1);
        end function;
    begin
        if rising_edge(clk) then
            -- p: the run
            p_ld <= p_ld(4 downto 1) & p_acc;
            if p_acc = '1' then
                p_on  <= '1';
                p_p   <= o_ps;
                p_lm  <= o_lm;
                p_fin <= o_one;
                p_ue  <= o_ue;
                p_ih  <= o_ih;
                p_ws  <= o_ws;
                p_clr <= '0';
            else
                if p_fin = '1' then
                    p_on <= '0';
                end if;
                p_p   <= p_p + 1;                                         -- (runs on: the stroke before, had it been longer)
                p_ue  <= p_ue + signed(resize(p_ih & '0', 12));
                p_fin <= '0';
                if p_on = '1' and (p_p = p_lm or p_p(10 downto 9) = "01") then p_fin <= '1'; end if;
            end if;
            if p_on = '1' or p_acc = '1' then
                p_dc <= (others => '0');
                p_dr <= '0';
            elsif p_dc = 5 then
                p_dr <= '1';
            else
                p_dc <= p_dc + 1;
            end if;
            if q_go = '1' then
                p_on  <= '1';
                p_p   <= (others => '0');
                p_lm  <= signed(resize(s_wm & "00", 11)) - 2;
                p_fin <= '0';
                p_ws  <= '0';
                p_clr <= '1';
                p_ld  <= "00001";
                p_dr  <= '0';
            end if;

            -- p1
            p1_ue <= p_ue;
            p1_uo <= p_ue + signed(resize(p_ih, 12));
            if p_ld(1) = '1' then
                p1_t2 <= o_t2;
            end if;
            -- p2
            p2_we <= f_edge(p1_ue, p1_t2);
            p2_wo <= f_edge(p1_uo, p1_t2);
            p2_sg <= p1_uo(11);
            if q_bk = '0' then p2_o <= q_pa; else p2_o <= q_pb; end if;
            if p_ld(2) = '1' then
                if p_clr = '1' then                                       -- black, or a warm white
                    p2_y  <= e_pap & e_pap & e_pap & '0' & e_pap & e_pap & '0';
                    p2_u  <= (others => '0');
                    p2_c  <= (others => '0');
                    p2_fa <= to_unsigned(16, 5);
                    p2_fl <= '1';
                else
                    p2_y  <= o_y;
                    p2_u  <= o_u;
                    p2_c  <= o_c;
                    p2_fa <= e_bas;
                    p2_fl <= p_ws;
                end if;
            end if;
            -- p3
            v_ae := C_FALL(to_integer(p2_we));
            v_ao := C_FALL(to_integer(p2_wo));
            if p2_fl = '1' then
                v_ae := p2_fa;
                v_ao := p2_fa;
            end if;
            p3_ae <= v_ae;
            p3_ao <= v_ao;
            if p2_sg = '1' then p3_ac <= v_ao; else p3_ac <= v_ae; end if;      -- colour: the bin nearer the middle
            p3_de <= signed('0' & p2_y) - signed('0' & p2_o(23 downto 17));
            p3_do <= signed('0' & p2_y) - signed('0' & p2_o(16 downto 10));
            p3_du <= resize(p2_u, 6) - resize(signed(p2_o(9 downto 5)), 6);
            p3_dc <= resize(p2_c, 6) - resize(signed(p2_o(4 downto 0)), 6);
            p3_o  <= p2_o;
            -- p4
            p4_ye <= f_mul(p3_de, p3_ae);
            p4_yo <= f_mul(p3_do, p3_ao);
            p4_u  <= f_mul(p3_du, p3_ac);
            p4_c  <= f_mul(p3_dc, p3_ac);
            p4_o  <= p3_o;
            -- p5
            p5_w <= std_logic_vector(f_mix(signed(p4_o(23 downto 17)), p4_ye)) & std_logic_vector(f_mix(signed(p4_o(16 downto 10)), p4_yo))
                    & std_logic_vector(f_mix(signed(p4_o(9 downto 5)), p4_u)) & std_logic_vector(f_mix(signed(p4_o(4 downto 0)), p4_c));

            v_wb := p_wa;                                                 -- where p5 goes: five pairs behind p
            v_wn := to_signed(1, 11);
            if p_ld(5) = '1' then
                v_wb := p_p;
                v_wn := to_signed(-4, 11);
            end if;
            p_wa <= v_wb + v_wn;
            p_wv <= p_wv(4 downto 1) & (p_on and not p_p(10) and not p_p(9));
            if q_go = '1' then
                p_wv <= (others => '0');
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The shown bank: four pixels a word (t9 place, t10 word, t11 bank, t12 light and colour)
    ---------------------------------------------------------------------------
    p_show : process(clk)
    begin
        if rising_edge(clk) then
            if s_av(8) = '1' and s_av(9) = '0' then
                d_x <= (others => '0');
            else
                d_x <= d_x + 1;
            end if;
            d_s1 <= d_x(1);
            d_s2 <= d_s1;
            if q_bk = '0' then d_q <= q_pb; else d_q <= q_pa; end if;
            if d_s2 = '0' then
                s_ey <= unsigned(d_q(23 downto 17)) & unsigned(d_q(23 downto 21));
            else
                s_ey <= unsigned(d_q(16 downto 10)) & unsigned(d_q(16 downto 14));
            end if;
            s_eu <= signed(d_q(9 downto 5)) & "00000";
            s_ev <= signed(d_q(4 downto 0)) & "00000";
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
            s_out.field_n <= s_rs(s_rs'high);
            s_out.vsync_n <= s_rs(s_rs'high - 1);
            s_out.hsync_n <= s_rs(s_rs'high - 2);
        end if;
    end process;

    data_out <= s_out;

end architecture;
