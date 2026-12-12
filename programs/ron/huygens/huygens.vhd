-- HUYGENS v0.1.0 - every edge in the picture sends out waves (concept round 11, 2026-12-12)
--
-- The picture is cut into levels by its tone. The outline between the levels
-- is the source; every pixel is coloured by its distance to the nearest piece
-- of outline, in bands, so each edge sits in a set of rings that hug its shape,
-- meet the rings of the next edge and travel when Flow is turned.
--
-- There is no frame memory. The distance comes from two partial answers:
--   confirmed  one stored line of nearest-outline vectors (4 x 4 px cells). Each
--              cell row takes the three cells above it and its own crossings,
--              then one sweep each way along the row. Everything at or above
--              the beam is exact to a fraction of a cell.
--   borrowed   outline below the beam has not arrived yet, so the heights where
--              each 8-px column crossed an outline in the LAST field are kept
--              (8 a column). Each row turns the nearest remembered height of
--              every column into a parabola; their lower envelope along the
--              row (a stack, one short division an entry) is the distance to
--              anything below.
-- The smaller of the two goes through a serial square root to a phase, two
-- rows of phases are kept, and the picture is read out between the four cells
-- round each pixel, 13 lines behind the input.
--
-- Controls
--   registers_in(0)    K1 Level     where in the tone range the outline is cut (6 % .. 94 %)
--   registers_in(1)    K2 Palette   Night / Spectrum / Solar / Candy / Lagoon / Frost / Op / Ember
--   registers_in(2)    K3 Detail    Low / Medium / High / Full: how much the tone is smoothed first
--   registers_in(3)    K4 Grow      Even, 1 .. 7: rings widen past 512 px .. 8 px (each doubling counts once)
--   registers_in(4)    K5 Flow      rings travel; still in the middle, inwards below, outwards above
--   registers_in(5)    K6 Video     the camera's tone bends the rings (2.5 bands over the range at full)
--   registers_in(6)(0) S7  Levels   One / Three
--   registers_in(6)(1) S8  Draw     Bands / Lines
--   registers_in(6)(2) S9  Shade    Flat / Round
--   registers_in(6)(3) S10 Waves    Through (the bands run on through the outline) / From edge
--   registers_in(6)(4) S11 Source   Video / Osc
--   registers_in(7)    P12 Rings    band width, 90 px down to 11 px at 1080 (scaled to the raster)
--
-- Latency 48 clocks in every mode (processing_delay_clks = 48). The active
-- window is generated (parity-locked start, own pixel count). Output lines
-- 0 .. 10 are black: the first cell row is not finished before line 11.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture huygens of program_top is

    ---------------------------------------------------------------------------
    -- Helpers
    ---------------------------------------------------------------------------
    -- n x n modulo 16, from n modulo 8
    function f_sq16(n : std_logic_vector(2 downto 0)) return unsigned is
    begin
        case n is
            when "000" | "100" => return "0000";
            when "001" | "111" => return "0001";
            when "010" | "110" => return "0100";
            when others        => return "1001";
        end case;
    end function;

    -- record code = 5 x (crossing to the right) + (crossing below); "free" = no crossing below yet
    function f_free(c : unsigned(4 downto 0)) return boolean is
    begin
        return c = 0 or c = 5 or c = 10 or c = 15 or c = 20;
    end function;

    function f_hx5(h : unsigned(2 downto 0)) return unsigned is
    begin
        case to_integer(h) is
            when 0      => return to_unsigned(0, 5);
            when 1      => return to_unsigned(5, 5);
            when 2      => return to_unsigned(10, 5);
            when 3      => return to_unsigned(15, 5);
            when others => return to_unsigned(20, 5);
        end case;
    end function;

    -- record code -> crossing to the right (3) & crossing below (3)
    function f_dec(c : std_logic_vector(4 downto 0)) return std_logic_vector is
    begin
        case c is
            when "00000" => return "000000";
            when "00001" => return "000001";
            when "00010" => return "000010";
            when "00011" => return "000011";
            when "00100" => return "000100";
            when "00101" => return "001000";
            when "00110" => return "001001";
            when "00111" => return "001010";
            when "01000" => return "001011";
            when "01001" => return "001100";
            when "01010" => return "010000";
            when "01011" => return "010001";
            when "01100" => return "010010";
            when "01101" => return "010011";
            when "01110" => return "010100";
            when "01111" => return "011000";
            when "10000" => return "011001";
            when "10001" => return "011010";
            when "10010" => return "011011";
            when "10011" => return "011100";
            when "10100" => return "100000";
            when "10101" => return "100001";
            when "10110" => return "100010";
            when "10111" => return "100011";
            when "11000" => return "100100";
            when others  => return "000000";
        end case;
    end function;

    -- index of the top set bit
    function f_msb(g : unsigned(8 downto 0)) return unsigned is
    begin
        for i in 8 downto 1 loop
            if g(i) = '1' then
                return to_unsigned(i, 4);
            end if;
        end loop;
        return to_unsigned(0, 4);
    end function;

    -- own seed: il & horizontal index (0 none, 1..4) & vertical index (0 none, 1..4)
    --           -> |x| (4) & |y| (5) & squared length (10)
    function f_seed(k : std_logic_vector(6 downto 0)) return std_logic_vector is
    begin
        case k is
            when "0000000" => return "0000000000000000000";   --  0  0 ->  0  0 0
            when "0000001" => return "0000000100000000100";   --  0  2 ->  0  2 4
            when "0000010" => return "0000001100000100100";   --  0  6 ->  0  6 36
            when "0000011" => return "0000010100001100100";   --  0 10 ->  0 10 100
            when "0000100" => return "0000011100011000100";   --  0 14 ->  0 14 196
            when "0001000" => return "0010000000000000100";   --  2  0 ->  2  0 4
            when "0001001" => return "0001000010000000010";   --  2  2 ->  1  1 2
            when "0001010" => return "0010000000000000100";   --  2  6 ->  2  0 4
            when "0001011" => return "0010000000000000100";   --  2 10 ->  2  0 4
            when "0001100" => return "0010000000000000100";   --  2 14 ->  2  0 4
            when "0010000" => return "0110000000000100100";   --  6  0 ->  6  0 36
            when "0010001" => return "0000000100000000100";   --  6  2 ->  0  2 4
            when "0010010" => return "0011000110000010010";   --  6  6 ->  3  3 18
            when "0010011" => return "0100000110000011001";   --  6 10 ->  4  3 25
            when "0010100" => return "0101000100000011101";   --  6 14 ->  5  2 29
            when "0011000" => return "1010000000001100100";   -- 10  0 -> 10  0 100
            when "0011001" => return "0000000100000000100";   -- 10  2 ->  0  2 4
            when "0011010" => return "0011001000000011001";   -- 10  6 ->  3  4 25
            when "0011011" => return "0101001010000110010";   -- 10 10 ->  5  5 50
            when "0011100" => return "0111001010001001010";   -- 10 14 ->  7  5 74
            when "0100000" => return "1110000000011000100";   -- 14  0 -> 14  0 196
            when "0100001" => return "0000000100000000100";   -- 14  2 ->  0  2 4
            when "0100010" => return "0010001010000011101";   -- 14  6 ->  2  5 29
            when "0100011" => return "0101001110001001010";   -- 14 10 ->  5  7 74
            when "0100100" => return "0111001110001100010";   -- 14 14 ->  7  7 98
            when "1000000" => return "0000000000000000000";   --  0  0 ->  0  0 0
            when "1000001" => return "0000001000000010000";   --  0  4 ->  0  4 16
            when "1000010" => return "0000011000010010000";   --  0 12 ->  0 12 144
            when "1000011" => return "0000101000110010000";   --  0 20 ->  0 20 400
            when "1000100" => return "0000111001100010000";   --  0 28 ->  0 28 784
            when "1001000" => return "0010000000000000100";   --  2  0 ->  2  0 4
            when "1001001" => return "0010000000000000100";   --  2  4 ->  2  0 4
            when "1001010" => return "0010000000000000100";   --  2 12 ->  2  0 4
            when "1001011" => return "0010000000000000100";   --  2 20 ->  2  0 4
            when "1001100" => return "0010000000000000100";   --  2 28 ->  2  0 4
            when "1010000" => return "0110000000000100100";   --  6  0 ->  6  0 36
            when "1010001" => return "0010000110000001101";   --  6  4 ->  2  3 13
            when "1010010" => return "0101000100000011101";   --  6 12 ->  5  2 29
            when "1010011" => return "0110000000000100100";   --  6 20 ->  6  0 36
            when "1010100" => return "0110000000000100100";   --  6 28 ->  6  0 36
            when "1011000" => return "1010000000001100100";   -- 10  0 -> 10  0 100
            when "1011001" => return "0001000110000001010";   -- 10  4 ->  1  3 10
            when "1011010" => return "0110001010000111101";   -- 10 12 ->  6  5 61
            when "1011011" => return "1000001000001010000";   -- 10 20 ->  8  4 80
            when "1011100" => return "1001000110001011010";   -- 10 28 ->  9  3 90
            when "1100000" => return "1110000000011000100";   -- 14  0 -> 14  0 196
            when "1100001" => return "0000001000000010000";   -- 14  4 ->  0  4 16
            when "1100010" => return "0110001110001010101";   -- 14 12 ->  6  7 85
            when "1100011" => return "1001001110010000010";   -- 14 20 ->  9  7 130
            when "1100100" => return "1011001100010011101";   -- 14 28 -> 11  6 157
            when others => return "0000000000000000000";
        end case;
    end function;


    -- palette: look (3) & side & band (4) -> Y (6) & Cb (5) & Cr (5)
    type t_pal is array (0 to 255) of std_logic_vector(15 downto 0);
    constant C_PAL : t_pal := (
          0 => "0001010000100000",
          1 => "0001110001000000",
          2 => "0010010001000000",
          3 => "0011000001000001",
          4 => "0100000001000010",
          5 => "0101000000100011",
          6 => "0110100000000100",
          7 => "1000011111000100",
          8 => "1010011110100011",
          9 => "1100011110000010",
         10 => "1100111110100000",
         11 => "1011111111111110",
         12 => "1001100000111101",
         13 => "0111000001111101",
         14 => "0100110001111110",
         15 => "0011000001011111",
         16 => "1000011110100101",
         17 => "1010111110000011",
         18 => "1101101110100001",
         19 => "1111011111100000",
         20 => "1000011110100101",
         21 => "1010111110000011",
         22 => "1101101110100001",
         23 => "1111011111100000",
         24 => "1000011110100101",
         25 => "1010111110000011",
         26 => "1101101110100001",
         27 => "1111011111100000",
         28 => "1000011110100101",
         29 => "1010111110000011",
         30 => "1101101110100001",
         31 => "1111011111100000",
         32 => "0101111111100110",
         33 => "0111111110100101",
         34 => "1001111101100100",
         35 => "1011111101000011",
         36 => "1011101101100000",
         37 => "1010101110011110",
         38 => "1001001111111100",
         39 => "1000010000111011",
         40 => "1000010001111011",
         41 => "0111000010011100",
         42 => "0110000010111110",
         43 => "0101100010100000",
         44 => "0110000010000010",
         45 => "0110100001100100",
         46 => "0110110001000101",
         47 => "0110100000000101",
         48 => "0101111111100110",
         49 => "0111111110100101",
         50 => "1001111101100100",
         51 => "1011111101000011",
         52 => "1011101101100000",
         53 => "1010101110011110",
         54 => "1001001111111100",
         55 => "1000010000111011",
         56 => "1000010001111011",
         57 => "0111000010011100",
         58 => "0110000010111110",
         59 => "0101100010100000",
         60 => "0110000010000010",
         61 => "0110100001100100",
         62 => "0110110001000101",
         63 => "0110100000000101",
         64 => "1110111111000001",
         65 => "1100011101100010",
         66 => "1001101110000100",
         67 => "0110111111000101",
         68 => "0101010000100101",
         69 => "0011110001000010",
         70 => "0010110001100001",
         71 => "0010000001000000",
         72 => "1110111111000001",
         73 => "1100011101100010",
         74 => "1001101110000100",
         75 => "0110111111000101",
         76 => "0101010000100101",
         77 => "0011110001000010",
         78 => "0010110001100001",
         79 => "0010000001000000",
         80 => "1110111111000001",
         81 => "1100011101100010",
         82 => "1001101110000100",
         83 => "0110111111000101",
         84 => "0101010000100101",
         85 => "0011110001000010",
         86 => "0010110001100001",
         87 => "0010000001000000",
         88 => "1110111111000001",
         89 => "1100011101100010",
         90 => "1001101110000100",
         91 => "0110111111000101",
         92 => "0101010000100101",
         93 => "0011110001000010",
         94 => "0010110001100001",
         95 => "0010000001000000",
         96 => "1000100000000101",
         97 => "1101001101100010",
         98 => "1010110001011100",
         99 => "0111110010000001",
        100 => "1011011111111100",
        101 => "1010011110000100",
        102 => "1111010000000000",
        103 => "0111010010011101",
        104 => "1000100000000101",
        105 => "1101001101100010",
        106 => "1010110001011100",
        107 => "0111110010000001",
        108 => "1011011111111100",
        109 => "1010011110000100",
        110 => "1111010000000000",
        111 => "0111010010011101",
        112 => "1000100000000101",
        113 => "1101001101100010",
        114 => "1010110001011100",
        115 => "0111110010000001",
        116 => "1011011111111100",
        117 => "1010011110000100",
        118 => "1111010000000000",
        119 => "0111010010011101",
        120 => "1000100000000101",
        121 => "1101001101100010",
        122 => "1010110001011100",
        123 => "0111110010000001",
        124 => "1011011111111100",
        125 => "1010011110000100",
        126 => "1111010000000000",
        127 => "0111010010011101",
        128 => "1111001111111111",
        129 => "1100010000011101",
        130 => "1001000000111011",
        131 => "0110110001111100",
        132 => "0100110010011110",
        133 => "0100000001100000",
        134 => "0100110001100010",
        135 => "0110110000100100",
        136 => "1111001111111111",
        137 => "1100010000011101",
        138 => "1001000000111011",
        139 => "0110110001111100",
        140 => "0100110010011110",
        141 => "0100000001100000",
        142 => "0100110001100010",
        143 => "0110110000100100",
        144 => "1000011110100101",
        145 => "1010111110000011",
        146 => "1101101110100001",
        147 => "1111011111100000",
        148 => "1000011110100101",
        149 => "1010111110000011",
        150 => "1101101110100001",
        151 => "1111011111100000",
        152 => "1000011110100101",
        153 => "1010111110000011",
        154 => "1101101110100001",
        155 => "1111011111100000",
        156 => "1000011110100101",
        157 => "1010111110000011",
        158 => "1101101110100001",
        159 => "1111011111100000",
        160 => "1111010000000000",
        161 => "1101100000111110",
        162 => "1010100001111101",
        163 => "0111100010011101",
        164 => "1111010000000000",
        165 => "1101100000111110",
        166 => "1010100001111101",
        167 => "0111100010011101",
        168 => "1111010000000000",
        169 => "1101100000111110",
        170 => "1010100001111101",
        171 => "0111100010011101",
        172 => "1111010000000000",
        173 => "1101100000111110",
        174 => "1010100001111101",
        175 => "0111100010011101",
        176 => "1000011110100101",
        177 => "1010111110000011",
        178 => "1101101110100001",
        179 => "1111011111100000",
        180 => "1000011110100101",
        181 => "1010111110000011",
        182 => "1101101110100001",
        183 => "1111011111100000",
        184 => "1000011110100101",
        185 => "1010111110000011",
        186 => "1101101110100001",
        187 => "1111011111100000",
        188 => "1000011110100101",
        189 => "1010111110000011",
        190 => "1101101110100001",
        191 => "1111011111100000",
        192 => "0000010000000000",
        193 => "1111000000000000",
        194 => "0000010000000000",
        195 => "1111000000000000",
        196 => "0000010000000000",
        197 => "1111000000000000",
        198 => "0000010000000000",
        199 => "1111000000000000",
        200 => "0000010000000000",
        201 => "1111000000000000",
        202 => "0000010000000000",
        203 => "1111000000000000",
        204 => "0000010000000000",
        205 => "1111000000000000",
        206 => "0000010000000000",
        207 => "1111000000000000",
        208 => "0000010000000000",
        209 => "1111000000000000",
        210 => "0000010000000000",
        211 => "1111000000000000",
        212 => "0000010000000000",
        213 => "1111000000000000",
        214 => "0000010000000000",
        215 => "1111000000000000",
        216 => "0000010000000000",
        217 => "1111000000000000",
        218 => "0000010000000000",
        219 => "1111000000000000",
        220 => "0000010000000000",
        221 => "1111000000000000",
        222 => "0000010000000000",
        223 => "1111000000000000",
        224 => "1111011111100000",
        225 => "1101101110100001",
        226 => "1010111110000011",
        227 => "1000011110100101",
        228 => "1111011111100000",
        229 => "1101101110100001",
        230 => "1010111110000011",
        231 => "1000011110100101",
        232 => "1111011111100000",
        233 => "1101101110100001",
        234 => "1010111110000011",
        235 => "1000011110100101",
        236 => "1111011111100000",
        237 => "1101101110100001",
        238 => "1010111110000011",
        239 => "1000011110100101",
        240 => "0111100010011101",
        241 => "1010100001111101",
        242 => "1101100000111110",
        243 => "1111010000000000",
        244 => "0111100010011101",
        245 => "1010100001111101",
        246 => "1101100000111110",
        247 => "1111010000000000",
        248 => "0111100010011101",
        249 => "1010100001111101",
        250 => "1101100000111110",
        251 => "1111010000000000",
        252 => "0111100010011101",
        253 => "1010100001111101",
        254 => "1101100000111110",
        255 => "1111010000000000"
    );

    -- shading: round & lines & key & index (4) -> gain (4, eighths) & white (3)
    function f_shade(k : std_logic_vector(6 downto 0)) return std_logic_vector is
    begin
        case k is
            when "0000000" => return "1000001";   -- 8 1
            when "0000001" => return "1000001";   -- 8 1
            when "0000010" => return "1000001";   -- 8 1
            when "0000011" => return "1000001";   -- 8 1
            when "0000100" => return "1000001";   -- 8 1
            when "0000101" => return "1000001";   -- 8 1
            when "0000110" => return "1000001";   -- 8 1
            when "0000111" => return "1000001";   -- 8 1
            when "0001000" => return "1000001";   -- 8 1
            when "0001001" => return "1000001";   -- 8 1
            when "0001010" => return "1000001";   -- 8 1
            when "0001011" => return "1000001";   -- 8 1
            when "0001100" => return "1000001";   -- 8 1
            when "0001101" => return "1000001";   -- 8 1
            when "0001110" => return "1000001";   -- 8 1
            when "0001111" => return "1000001";   -- 8 1
            when "0010000" => return "0010001";   -- 2 1
            when "0010001" => return "0011001";   -- 3 1
            when "0010010" => return "0101001";   -- 5 1
            when "0010011" => return "0111001";   -- 7 1
            when "0010100" => return "1000001";   -- 8 1
            when "0010101" => return "1000001";   -- 8 1
            when "0010110" => return "1000001";   -- 8 1
            when "0010111" => return "1000001";   -- 8 1
            when "0011000" => return "1000001";   -- 8 1
            when "0011001" => return "1000001";   -- 8 1
            when "0011010" => return "1000001";   -- 8 1
            when "0011011" => return "1000001";   -- 8 1
            when "0011100" => return "1000001";   -- 8 1
            when "0011101" => return "1000001";   -- 8 1
            when "0011110" => return "1000001";   -- 8 1
            when "0011111" => return "1000001";   -- 8 1
            when "0100000" => return "1000111";   -- 8 7
            when "0100001" => return "0111111";   -- 7 7
            when "0100010" => return "0111110";   -- 7 6
            when "0100011" => return "0110101";   -- 6 5
            when "0100100" => return "0101011";   -- 5 3
            when "0100101" => return "0100010";   -- 4 2
            when "0100110" => return "0100010";   -- 4 2
            when "0100111" => return "0011001";   -- 3 1
            when "0101000" => return "0011001";   -- 3 1
            when "0101001" => return "0010001";   -- 2 1
            when "0101010" => return "0010001";   -- 2 1
            when "0101011" => return "0010001";   -- 2 1
            when "0101100" => return "0001001";   -- 1 1
            when "0101101" => return "0001001";   -- 1 1
            when "0101110" => return "0001001";   -- 1 1
            when "0101111" => return "0001001";   -- 1 1
            when "0110000" => return "1000111";   -- 8 7
            when "0110001" => return "0111111";   -- 7 7
            when "0110010" => return "0111110";   -- 7 6
            when "0110011" => return "0110101";   -- 6 5
            when "0110100" => return "0101011";   -- 5 3
            when "0110101" => return "0100010";   -- 4 2
            when "0110110" => return "0100010";   -- 4 2
            when "0110111" => return "0011001";   -- 3 1
            when "0111000" => return "0011001";   -- 3 1
            when "0111001" => return "0010001";   -- 2 1
            when "0111010" => return "0010001";   -- 2 1
            when "0111011" => return "0010001";   -- 2 1
            when "0111100" => return "0001001";   -- 1 1
            when "0111101" => return "0001001";   -- 1 1
            when "0111110" => return "0001001";   -- 1 1
            when "0111111" => return "0001001";   -- 1 1
            when "1000000" => return "0011001";   -- 3 1
            when "1000001" => return "0100001";   -- 4 1
            when "1000010" => return "0100001";   -- 4 1
            when "1000011" => return "0101001";   -- 5 1
            when "1000100" => return "0101001";   -- 5 1
            when "1000101" => return "0110001";   -- 6 1
            when "1000110" => return "0110001";   -- 6 1
            when "1000111" => return "0110001";   -- 6 1
            when "1001000" => return "0111001";   -- 7 1
            when "1001001" => return "0111001";   -- 7 1
            when "1001010" => return "0111001";   -- 7 1
            when "1001011" => return "1000001";   -- 8 1
            when "1001100" => return "1000001";   -- 8 1
            when "1001101" => return "1000001";   -- 8 1
            when "1001110" => return "1000010";   -- 8 2
            when "1001111" => return "1000010";   -- 8 2
            when "1010000" => return "0011001";   -- 3 1
            when "1010001" => return "0100001";   -- 4 1
            when "1010010" => return "0100001";   -- 4 1
            when "1010011" => return "0101001";   -- 5 1
            when "1010100" => return "0101001";   -- 5 1
            when "1010101" => return "0110001";   -- 6 1
            when "1010110" => return "0110001";   -- 6 1
            when "1010111" => return "0110001";   -- 6 1
            when "1011000" => return "0111001";   -- 7 1
            when "1011001" => return "0111001";   -- 7 1
            when "1011010" => return "0111001";   -- 7 1
            when "1011011" => return "1000001";   -- 8 1
            when "1011100" => return "1000001";   -- 8 1
            when "1011101" => return "1000001";   -- 8 1
            when "1011110" => return "1000010";   -- 8 2
            when "1011111" => return "1000010";   -- 8 2
            when "1100000" => return "1000111";   -- 8 7
            when "1100001" => return "1000100";   -- 8 4
            when "1100010" => return "0111010";   -- 7 2
            when "1100011" => return "0111001";   -- 7 1
            when "1100100" => return "0110001";   -- 6 1
            when "1100101" => return "0101001";   -- 5 1
            when "1100110" => return "0101001";   -- 5 1
            when "1100111" => return "0100001";   -- 4 1
            when "1101000" => return "0011001";   -- 3 1
            when "1101001" => return "0010001";   -- 2 1
            when "1101010" => return "0001001";   -- 1 1
            when "1101011" => return "0001001";   -- 1 1
            when "1101100" => return "0000001";   -- 0 1
            when "1101101" => return "0000001";   -- 0 1
            when "1101110" => return "0000001";   -- 0 1
            when "1101111" => return "0000001";   -- 0 1
            when "1110000" => return "1000111";   -- 8 7
            when "1110001" => return "1000100";   -- 8 4
            when "1110010" => return "0111010";   -- 7 2
            when "1110011" => return "0111001";   -- 7 1
            when "1110100" => return "0110001";   -- 6 1
            when "1110101" => return "0101001";   -- 5 1
            when "1110110" => return "0101001";   -- 5 1
            when "1110111" => return "0100001";   -- 4 1
            when "1111000" => return "0011001";   -- 3 1
            when "1111001" => return "0010001";   -- 2 1
            when "1111010" => return "0001001";   -- 1 1
            when "1111011" => return "0001001";   -- 1 1
            when "1111100" => return "0000001";   -- 0 1
            when "1111101" => return "0000001";   -- 0 1
            when "1111110" => return "0000001";   -- 0 1
            when "1111111" => return "0000001";   -- 0 1
            when others => return "1000001";
        end case;
    end function;

    ---------------------------------------------------------------------------
    -- Constants
    ---------------------------------------------------------------------------
    constant C_PROCESSING_DELAY_CLKS : natural := 48;
    constant C_RING : natural := 39;      -- sync ring: stage n in, stage n + 40 out
    constant C_FT   : natural := 32;      -- a row's final pass starts this long after its line start
    constant C_DW   : natural := 20;      -- read-out counter starts 22 clocks after the line start

    -- per look: a second palette inside the outline; a dark keyline between bands
    constant C_TWO : std_logic_vector(0 to 7) := "10001101";
    constant C_KEY : std_logic_vector(0 to 7) := "01000100";

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_rec  is array (0 to 511)  of std_logic_vector(7 downto 0);
    type t_line is array (0 to 511)  of std_logic_vector(55 downto 0);
    type t_ent  is array (0 to 2047) of std_logic_vector(11 downto 0);
    type t_bk   is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_stk  is array (0 to 255)  of std_logic_vector(47 downto 0);
    type t_res  is array (0 to 1023) of std_logic_vector(11 downto 0);
    type t_vs   is array (0 to 511)  of std_logic_vector(15 downto 0);
    type t_ring is array (0 to 255)  of std_logic_vector(15 downto 0);

    signal r_reca, r_recb : t_rec := (others => (others => '0'));   -- records, rows even / odd
    signal r_line : t_line := (others => (others => '0'));          -- the stored line
    signal r_ent  : t_ent  := (others => (others => '0'));          -- remembered crossings
    signal r_bk   : t_bk   := (others => (others => '0'));          -- a column's pointers
    signal r_stk  : t_stk  := (others => (others => '0'));          -- the envelope's stack
    signal r_res  : t_res  := (others => (others => '0'));          -- two result rows
    signal r_vs   : t_vs   := (others => (others => '0'));          -- smoothing down the screen
    signal r_rg   : t_ring := (others => (others => '0'));          -- syncs

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_reca : signal is true;
    attribute no_rw_check of r_recb : signal is true;
    attribute no_rw_check of r_line : signal is true;
    attribute no_rw_check of r_ent  : signal is true;
    attribute no_rw_check of r_bk   : signal is true;
    attribute no_rw_check of r_stk  : signal is true;
    attribute no_rw_check of r_res  : signal is true;
    attribute no_rw_check of r_vs   : signal is true;
    attribute no_rw_check of r_rg   : signal is true;

    signal s_reca_q, s_recb_q, s_rec_q, s_rec_qr : std_logic_vector(7 downto 0) := (others => '0');
    signal s_rec_own_r : std_logic := '0';
    signal s_reca_ra, s_recb_ra : unsigned(8 downto 0) := (others => '0');
    signal s_reca_wa, s_recb_wa : unsigned(8 downto 0) := (others => '0');
    signal s_reca_wd, s_recb_wd : std_logic_vector(7 downto 0) := (others => '0');
    signal s_reca_we, s_recb_we : std_logic := '0';
    signal s_la_q  : std_logic_vector(55 downto 0) := (others => '0');
    signal s_la_wd : std_logic_vector(55 downto 0);
    signal s_la_ra : unsigned(8 downto 0) := (others => '0');
    signal s_la_we : std_logic := '0';
    signal s_ent_q, s_ent_wd : std_logic_vector(11 downto 0) := (others => '0');
    signal s_ent_ra, s_ent_wa : unsigned(10 downto 0) := (others => '0');
    signal s_ent_we : std_logic := '0';
    signal s_bk_q, s_bk_wd : std_logic_vector(15 downto 0) := (others => '0');
    signal s_bk_ra, s_bk_wa : unsigned(7 downto 0) := (others => '0');
    signal s_bk_we : std_logic := '0';
    signal s_stk_q, s_stk_wd : std_logic_vector(47 downto 0) := (others => '0');
    signal s_stk_ra, s_stk_wa : unsigned(7 downto 0) := (others => '0');
    signal s_stk_we : std_logic := '0';
    signal s_res_q, s_res_wd : std_logic_vector(11 downto 0) := (others => '0');
    signal s_res_ra, s_res_wa : unsigned(9 downto 0) := (others => '0');
    signal s_res_we : std_logic := '0';
    signal vs_q    : std_logic_vector(15 downto 0) := (others => '0');
    signal vs_ra, vs_wa : unsigned(8 downto 0) := (others => '0');
    signal vs_we   : std_logic := '0';
    signal s_rgq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal p_q    : std_logic_vector(15 downto 0) := (others => '0');
    signal p_ra   : unsigned(7 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_il, s_sd : std_logic := '0';
    signal s_ncm1 : unsigned(8 downto 0) := to_unsigned(479, 9);
    signal s_nkm1 : unsigned(7 downto 0) := to_unsigned(239, 8);
    signal s_m20  : unsigned(15 downto 0) := (others => '0');
    signal s_mrun : unsigned(3 downto 0) := to_unsigned(11, 4);
    signal s_fdn  : unsigned(4 downto 0) := to_unsigned(22, 5);
    signal s_oix  : unsigned(6 downto 0) := to_unsigned(26, 7);
    signal s_oiy  : unsigned(7 downto 0) := to_unsigned(30, 8);
    signal s_eoff : unsigned(10 downto 0) := to_unsigned(425, 11);

    ---------------------------------------------------------------------------
    -- Controls (set once a field, in blanking)
    ---------------------------------------------------------------------------
    signal s_vq   : unsigned(5 downto 0) := (others => '0');
    signal s_kv, s_rv, s_fok, s_mclr : std_logic := '0';
    signal h_lev, h_ring : unsigned(9 downto 0) := (others => '0');
    signal s_sh, s_sht : unsigned(2 downto 0) := "011";
    signal s_look : unsigned(2 downto 0) := "000";
    signal s_kz   : std_logic_vector(1 downto 0) := "10";
    signal s_grow : unsigned(2 downto 0) := "000";
    signal s_three, s_lines, s_round, s_fedge, s_osc, s_two, s_key : std_logic := '0';
    signal r_lo   : unsigned(12 downto 0) := to_unsigned(64 * 8, 13);
    signal r_hi   : unsigned(12 downto 0) := to_unsigned(940 * 8, 13);
    signal s_span : unsigned(9 downto 0) := to_unsigned(876, 10);
    signal s_f10  : unsigned(9 downto 0) := (others => '0');
    signal mp_acc : unsigned(19 downto 0) := (others => '0');
    signal mp_b   : unsigned(9 downto 0) := (others => '0');
    signal s_th1, s_th2, s_th3 : unsigned(9 downto 0) := (others => '1');
    signal s_rr   : unsigned(9 downto 0) := (others => '0');
    signal dq_n   : unsigned(16 downto 0) := (others => '0');
    signal dq_r   : unsigned(9 downto 0) := (others => '0');
    signal s_bg   : unsigned(11 downto 0) := (others => '0');
    signal s_e13  : unsigned(12 downto 0) := (others => '0');
    signal s_m8   : unsigned(7 downto 0) := to_unsigned(128, 8);
    signal s_oct  : unsigned(2 downto 0) := "000";
    signal s_wl7  : unsigned(6 downto 0) := to_unsigned(95, 7);
    signal s_gk   : unsigned(3 downto 0) := to_unsigned(11, 4);
    signal s_gon  : std_logic := '0';
    signal s_flow : unsigned(17 downto 0) := (others => '0');
    signal o_pt   : unsigned(9 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Raster
    ---------------------------------------------------------------------------
    signal s1_y   : unsigned(9 downto 0) := (others => '0');
    signal s_av1, s1_hs, s1_vs, s1_fn : std_logic := '0';
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_x    : unsigned(10 downto 0) := (others => '0');
    signal s_ln   : unsigned(10 downto 0) := (others => '0');
    signal s_wcnt, s_wl : unsigned(11 downto 0) := (others => '0');
    signal s_lcnt, s_lper, s_lper8 : unsigned(11 downto 0) := (others => '0');
    signal s_lt, s_real, s_fld, s_lock, s_go, s_vb : std_logic := '0';
    signal s_rlast : unsigned(8 downto 0) := (others => '0');
    signal s_ftrig : std_logic := '0';
    signal s_frow  : signed(9 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Front end: source, smoothing, levels
    ---------------------------------------------------------------------------
    signal o_x, o_y, o_d, o_ld : unsigned(13 downto 0) := (others => '0');
    signal s2_l   : unsigned(9 downto 0) := (others => '0');
    signal s_avd  : std_logic_vector(12 downto 2) := (others => '0');
    signal h_n    : unsigned(14 downto 0) := (others => '1');     -- the line smoothing's value, inverted
    signal vs_qf, vs_new : unsigned(15 downto 0) := (others => '0');
    signal vs_nd   : signed(16 downto 0) := (others => '0');
    signal u_a, u_b, u_c, u_d, s_l0 : std_logic := '0';
    signal vs_col  : unsigned(8 downto 0) := (others => '0');
    signal r_min  : unsigned(9 downto 0) := (others => '1');
    signal r_max  : unsigned(9 downto 0) := (others => '0');
    signal lp_p   : unsigned(11 downto 0) := (others => '0');
    signal lp_d   : signed(12 downto 0) := (others => '0');
    signal lp_acc : unsigned(13 downto 0) := (others => '0');
    signal m_raw, m_st : std_logic_vector(3 downto 1) := "000";
    type t_c4a is array (1 to 3) of unsigned(3 downto 0);
    signal m_cnt  : t_c4a := (others => (others => '0'));
    signal f_t, s_tp, s_ct : unsigned(1 downto 0) := "00";
    signal f_x    : unsigned(10 downto 0) := (others => '0');
    signal f_av, f_avd : std_logic := '0';
    signal f_dc   : unsigned(4 downto 0) := (others => '0');
    signal s_fe_ctr, s_fe_sel, s_fe_new, s_fe_rmw : std_logic := '0';
    signal s_fe_o : unsigned(2 downto 0) := "000";
    signal s_hxa  : unsigned(2 downto 0) := "000";
    signal s_fe_ra, s_fe_last : unsigned(8 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- The stored line: controller, pipeline, sweep
    ---------------------------------------------------------------------------
    signal s_p1, s_pskip, s_row0, s_fin, s_dry, s_finp, s_l2r, s_lst, s_lgo : std_logic := '0';
    signal s_pc, s_fi, s_wc, s_row : unsigned(8 downto 0) := (others => '0');
    signal s_pq   : unsigned(2 downto 0) := "000";
    signal s_fs   : unsigned(2 downto 0) := "000";
    signal s_frr  : signed(9 downto 0) := (others => '0');
    signal s_cmb : std_logic := '0';
    signal ta_v, ta_ok, ta_mv, ta_first, ta_last, ta_seed : std_logic := '0';
    signal tb_v, tb_ok, tb_mv, tb_first, tb_last, tb_seed : std_logic := '0';
    signal tc_v, tc_mv, tc_first, tc_last, tc_seed : std_logic := '0';
    signal td_v, td_first, td_last, td_seed, td_mv : std_logic := '0';
    signal te_v, te_first, te_last, te_seed : std_logic := '0';
    signal tf_last : std_logic := '0';
    signal ta_side, tb_side, tc_side : std_logic_vector(1 downto 0) := "00";
    signal c_x, c_y, d_x, d_y, e_x, e_y, k_x, k_y : signed(13 downto 0) := (others => '0');
    signal c_dh   : unsigned(22 downto 0) := (others => '0');
    signal d_d, e_s, k_s : unsigned(26 downto 0) := (others => '0');
    signal d_vn   : signed(21 downto 0) := (others => '0');
    signal c_val, d_val, e_val, k_val : std_logic := '0';
    signal c_ins, d_ins, e_ins, p_ins : std_logic := '0';
    signal c_vyc, d_vyc, e_vyc, p_vyc : unsigned(2 downto 0) := "000";
    signal s_rec_ra : unsigned(8 downto 0) := (others => '0');
    signal s_rec_own, s_rec_own_d : std_logic := '0';
    signal rc_tc, rn_tc : std_logic_vector(1 downto 0) := "00";
    signal rc_hx, rc_o, rn_hx, rn_o : unsigned(2 downto 0) := "000";
    signal sh_q, sv_r : unsigned(2 downto 0) := "000";
    signal sh_n, sv_n : std_logic := '0';
    signal s_sx   : signed(5 downto 0) := (others => '0');
    signal s_sy   : signed(6 downto 0) := (others => '0');
    signal s_sd2  : unsigned(9 downto 0) := (others => '0');
    signal s_shas : std_logic := '0';
    signal ws1_ins, ws2_ins, ws3_ins : std_logic := '0';
    signal ws1_vyc, ws2_vyc, ws3_vyc : unsigned(2 downto 0) := "000";

    ---------------------------------------------------------------------------
    -- Remembered crossings: the scanner, the squarer
    ---------------------------------------------------------------------------
    signal l_run, l_rok, l_dir : std_logic := '0';
    signal l_st   : unsigned(3 downto 0) := (others => '0');
    signal l_m    : unsigned(7 downto 0) := (others => '0');
    signal l_m2   : unsigned(15 downto 0) := (others => '0');
    signal l_ra   : unsigned(8 downto 0) := (others => '0');
    signal l_head, l_o : unsigned(2 downto 0) := "000";
    signal l_cnto, l_cntn : unsigned(3 downto 0) := "0000";
    signal l_gap  : unsigned(4 downto 0) := "00000";               -- rows since the column last had a crossing
    signal l_t    : signed(12 downto 0) := (others => '0');
    signal l_ed   : std_logic := '0';
    signal l_f0, l_f1, l_f2, l_gok, l_a0, l_a1, l_new : std_logic := '0';
    signal l_hs   : unsigned(2 downto 0) := "000";
    signal l_cn1  : unsigned(3 downto 0) := "0000";
    signal l_gp1  : unsigned(4 downto 0) := "00000";
    signal q_lt   : std_logic := '0';
    signal s_g1, s_g2 : unsigned(4 downto 0) := "00000";
    signal l_e0, l_e1 : std_logic_vector(11 downto 0) := (others => '0');
    signal l_x0, l_x1, l_m0, l_m1, l_n0, l_has : std_logic := '0';
    signal l_w0, l_w1, l_w : unsigned(12 downto 0) := (others => '0');
    signal s_sq_fire, sq_busy, s_bl_new, s_bl_free : std_logic := '0';
    signal sq_p, sq_b : unsigned(11 downto 0) := (others => '0');
    signal sq_acc : unsigned(23 downto 0) := (others => '0');
    signal sq_m2  : unsigned(15 downto 0) := (others => '0');
    signal sq_cnt : unsigned(3 downto 0) := "0000";
    signal sq_m   : unsigned(7 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- The envelope: builder, read-out, the shared divider
    ---------------------------------------------------------------------------
    signal b_st   : std_logic_vector(2 downto 0) := "000";
    attribute fsm_encoding : string;
    attribute fsm_encoding of b_st : signal is "none";
    signal rf     : std_logic_vector(2 downto 0) := "000";
    attribute fsm_encoding of rf : signal is "none";
    signal eb_m, sp, sps : unsigned(7 downto 0) := (others => '0');
    signal ecn_m  : unsigned(7 downto 0) := (others => '1');      -- the candidate's column, inverted
    signal eb_h, s_e : unsigned(23 downto 0) := (others => '0');
    signal ecn_h  : unsigned(23 downto 0) := (others => '1');     -- its height, inverted
    signal s_inc  : signed(9 downto 0) := (others => '0');
    signal s_swf  : std_logic := '0';
    signal ec_z, eb_z, s_ci : unsigned(8 downto 0) := (others => '0');
    signal ec_pend, s_cur_ok, s_nxt_ok, s_nrdy, s_scan : std_logic := '0';
    signal pn     : signed(24 downto 0) := (others => '0');
    signal pg     : unsigned(7 downto 0) := (others => '0');
    signal dv_r   : unsigned(7 downto 0) := (others => '0');
    signal dv_n, dv_q : unsigned(8 downto 0) := (others => '0');
    signal dv_cnt : unsigned(3 downto 0) := "0000";
    signal dv_ovf : std_logic := '0';
    signal corr   : unsigned(15 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Root, scale, result rows
    ---------------------------------------------------------------------------
    type t_d26 is array (0 to 1) of unsigned(25 downto 0);
    type t_r14 is array (0 to 1) of unsigned(13 downto 0);
    type t_q13 is array (0 to 1) of unsigned(12 downto 0);
    type t_c4  is array (0 to 1) of unsigned(3 downto 0);
    signal q_d    : t_d26 := (others => (others => '0'));
    signal q_r    : t_r14 := (others => (others => '0'));
    signal q_root : t_q13 := (others => (others => '0'));
    signal q_cnt, q_j : t_c4 := (others => (others => '0'));
    signal q_ins, q_far, q_done, q_frz : std_logic_vector(1 downto 0) := "00";
    signal z_r    : unsigned(13 downto 0) := (others => '0');
    signal z_b    : unsigned(7 downto 0) := (others => '0');
    signal z_acc  : unsigned(21 downto 0) := (others => '0');
    signal z_cnt  : unsigned(3 downto 0) := "0000";
    signal z_ins, z_far : std_logic := '0';
    signal s_rc   : unsigned(8 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Read-out between the cells, the bend, drawing
    ---------------------------------------------------------------------------
    signal d_arm, d_blk : std_logic := '0';
    signal d_wait : unsigned(4 downto 0) := (others => '0');
    signal dxe    : unsigned(10 downto 0) := (others => '1');
    signal d_ra   : unsigned(8 downto 0) := (others => '0');
    signal d_ky   : unsigned(1 downto 0) := "00";
    signal d_t, d_b : std_logic_vector(11 downto 0) := (others => '0');
    signal d_vf   : signed(10 downto 0) := (others => '0');
    signal d_c    : unsigned(8 downto 0) := (others => '0');
    signal d_l, d_r, d_rp : unsigned(12 downto 0) := (others => '0');
    signal d_dh   : signed(12 downto 0) := (others => '0');
    signal d_o    : unsigned(14 downto 0) := (others => '0');
    signal i_rt, i_rb, i_lt, i_lb, d_mix, d_sc, d_mix2, d_sc2 : std_logic := '0';
    signal b_m    : unsigned(9 downto 0) := (others => '0');
    signal b_gs   : unsigned(11 downto 0) := (others => '0');
    signal b_acc  : unsigned(21 downto 0) := (others => '0');
    signal b_cnt  : unsigned(3 downto 0) := "0000";
    signal b_n    : unsigned(3 downto 0) := "0000";
    signal b_ld, b_first : std_logic := '0';
    signal b_prev : unsigned(8 downto 0) := (others => '0');
    signal b_d    : signed(9 downto 0) := (others => '0');
    signal b_dda  : unsigned(12 downto 0) := (others => '0');
    signal s_bf   : unsigned(14 downto 0) := (others => '0');
    signal w_c    : unsigned(14 downto 0) := (others => '0');
    signal w_side : std_logic := '0';
    signal w_near, w_near2 : unsigned(5 downto 0) := (others => '0');
    signal w_e    : unsigned(12 downto 0) := (others => '0');
    signal w_idx  : unsigned(3 downto 0) := (others => '0');
    signal w_py, w_py2 : unsigned(5 downto 0) := (others => '0');
    signal w_pu, w_pu2, w_pv, w_pv2 : signed(4 downto 0) := (others => '0');
    signal w_g    : unsigned(3 downto 0) := (others => '0');
    signal w_a, w_a2 : unsigned(2 downto 0) := "001";
    signal w_yg   : unsigned(9 downto 0) := (others => '0');
    signal w_ug, w_vg : signed(9 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Generated active window, output
    ---------------------------------------------------------------------------
    signal g_hsq, g_hsr, g_avq, g_avr, g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := "000";
    signal g_cnt  : unsigned(11 downto 0) := (others => '0');
    signal g_wm1  : unsigned(11 downto 0) := to_unsigned(1919, 12);
    signal s_gv45, s_gv46, s_gv47 : std_logic := '0';
    type t_sy is array (1 to 6) of std_logic_vector(2 downto 0);
    signal s_syd  : t_sy := (others => "000");
    signal s_qy, s_qy1, s_qy2, s_fy : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_qb, s_qb1, s_qb2, s_fb : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_qr, s_qr1, s_qr2, s_fr : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_oav  : std_logic := '0';
    signal s_osy  : std_logic_vector(2 downto 0) := "000";

begin

    ---------------------------------------------------------------------------
    -- Timing class: cells across, remembered columns, the settings that keep
    -- the picture the same size on every raster
    ---------------------------------------------------------------------------
    p_tid : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            case to_integer(unsigned(s_tid)) is
                when 0 | 4 | 8 | 12 =>
                    s_ncm1 <= to_unsigned(179, 9); s_nkm1 <= to_unsigned(89, 8);  s_m20 <= to_unsigned(7921, 16);
                    s_sd   <= '1';
                    s_mrun <= to_unsigned(5, 4);   s_fdn <= to_unsigned(16, 5);
                    s_oix  <= to_unsigned(68, 7);  s_eoff <= to_unsigned(1874, 11);
                when 5 | 6 | 14 =>
                    s_ncm1 <= to_unsigned(319, 9); s_nkm1 <= to_unsigned(159, 8); s_m20 <= to_unsigned(25281, 16);
                    s_sd   <= '0';
                    s_mrun <= to_unsigned(7, 4);   s_fdn <= to_unsigned(18, 5);
                    s_oix  <= to_unsigned(38, 7);  s_eoff <= to_unsigned(1024, 11);
                when others =>
                    s_ncm1 <= to_unsigned(479, 9); s_nkm1 <= to_unsigned(239, 8); s_m20 <= to_unsigned(57121, 16);
                    s_sd   <= '0';
                    s_mrun <= to_unsigned(11, 4);  s_fdn <= to_unsigned(22, 5);
                    s_oix  <= to_unsigned(26, 7);  s_eoff <= to_unsigned(425, 11);
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 8 | 1 | 2 | 10 => s_il <= '1';
                when others             => s_il <= '0';
            end case;
            -- the smoothing's shift: Detail's four steps, one more above SD (1 .. 5); s_sht is one less
            if s_sd = '1' then
                s_sh  <= to_unsigned(4, 3) - resize(unsigned(s_kz), 3);
                s_sht <= to_unsigned(3, 3) - resize(unsigned(s_kz), 3);
            else
                s_sh  <= to_unsigned(5, 3) - resize(unsigned(s_kz), 3);
                s_sht <= to_unsigned(4, 3) - resize(unsigned(s_kz), 3);
            end if;
            -- rows a column must have been empty for a further crossing in it to be remembered
            -- (about 1/67 of the picture height for its first four, 1/22 after)
            case to_integer(unsigned(s_tid)) is
                when 0 | 8                => s_g1 <= to_unsigned(1, 5); s_g2 <= to_unsigned(3, 5);
                when 4 | 12 | 1 | 2 | 10  => s_g1 <= to_unsigned(2, 5); s_g2 <= to_unsigned(6, 5);
                when 5 | 6 | 14           => s_g1 <= to_unsigned(3, 5); s_g2 <= to_unsigned(8, 5);
                when others               => s_g1 <= to_unsigned(4, 5); s_g2 <= to_unsigned(12, 5);
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0          => s_oiy <= to_unsigned(137, 8);
                when 4          => s_oiy <= to_unsigned(68, 8);
                when 8          => s_oiy <= to_unsigned(114, 8);
                when 12         => s_oiy <= to_unsigned(57, 8);
                when 5 | 6 | 14 => s_oiy <= to_unsigned(46, 8);
                when 1 | 2 | 10 => s_oiy <= to_unsigned(61, 8);
                when others     => s_oiy <= to_unsigned(30, 8);
            end case;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Raster: pixel and line counters, lines carried on through blanking, the
    -- start of each row's final pass a fixed time after its line start
    ---------------------------------------------------------------------------
    p_ras : process(clk)
        variable v_rise : std_logic;
    begin
        if rising_edge(clk) then
            s1_y  <= unsigned(data_in.y);
            s_av1 <= data_in.avid;
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            v_rise := data_in.avid and not s_av1;

            s_vb <= '0';
            if s_av1 = '1' then
                s_nav <= (others => '0');
            elsif s_nav(10) = '0' then
                s_nav <= s_nav + 1;
                if s_nav = 1023 then
                    s_vb <= '1';                              -- blanking between fields has begun
                end if;
            end if;

            if data_in.avid = '1' and s_av1 = '1' then
                s_x <= s_x + 1;
            else
                s_x <= (others => '0');
            end if;

            if s_av1 = '1' then
                s_wcnt <= s_wcnt + 1;
            else
                if s_wcnt /= 0 then
                    s_wl <= s_wcnt;
                end if;
                s_wcnt <= (others => '0');
            end if;

            s_lt    <= '0';
            s_fld   <= '0';
            s_lper8 <= s_lper + 8;
            if v_rise = '1' then
                s_lcnt <= (others => '0');
                s_lt   <= '1';
                s_real <= '1';
                if s_nav(10) = '1' then
                    s_ln  <= (others => '0');
                    s_fld <= '1';
                    s_go  <= s_lock;
                else
                    s_ln <= s_ln + 1;
                    if s_real = '1' then
                        s_lper <= s_lcnt;
                        s_lock <= '1';
                    end if;
                end if;
            elsif s_lcnt = s_lper8 and s_lock = '1' then
                -- a line start that did not come: carry on at the measured period
                s_lcnt <= to_unsigned(8, 12);
                s_lt   <= '1';
                s_real <= '0';
                s_ln   <= s_ln + 1;
            else
                s_lcnt <= s_lcnt + 1;
            end if;

            s_ftrig <= '0';
            if s_fld = '1' then
                s_rlast <= (others => '0');
            end if;
            if s_lt = '1' and s_ln(1 downto 0) = "10" and s_real = '1' then
                s_rlast <= s_ln(10 downto 2);
            end if;
            if s_lcnt = to_unsigned(C_FT, 12) and s_ln(1 downto 0) = "10" and s_ln >= 6 and s_go = '1' then
                s_frow  <= signed(resize(s_ln(10 downto 2), 10)) - 2;
                s_ftrig <= '1';
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Source: the picture's luma, or the oscillator (three slow triangles:
    -- across, down, on the diagonal). Then smoothing along the line.
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_ta, v_tb, v_tc : unsigned(8 downto 0);
        variable v_sum : unsigned(10 downto 0);
        variable v_hd, v_h1 : signed(15 downto 0);
        variable v_h17, v_u17 : unsigned(16 downto 0);
    begin
        if rising_edge(clk) then
            if data_in.avid = '1' and s_av1 = '1' then
                o_x <= o_x + resize(s_oix, 14);
                o_d <= o_d + resize(s_oix, 14);
            else
                o_x <= o_pt(8 downto 0) & "00000";
                o_d <= o_ld;
            end if;
            -- down the screen: set once in the blanking between fields (after the drift has stepped),
            -- stepped at every line start (the diagonal starts each line from the value before the step).
            -- One drift counter t: across starts at 2t, down at -t - 1, the diagonal at t - 1.
            if data_in.avid = '1' and s_av1 = '0' then
                o_y <= o_y + resize(s_oiy, 14);
            elsif s_vq = 41 then
                o_y <= (not o_pt) & "0000";
            end if;
            o_ld <= o_y + (o_pt(8 downto 0) & "00000");
            if o_x(13) = '1' then v_ta := not o_x(12 downto 4); else v_ta := o_x(12 downto 4); end if;
            if o_y(13) = '1' then v_tb := not o_y(12 downto 4); else v_tb := o_y(12 downto 4); end if;
            if o_d(13) = '1' then v_tc := not o_d(12 downto 4); else v_tc := o_d(12 downto 4); end if;
            v_sum := resize(v_ta, 11) + resize(v_tb, 11) + resize(v_tc, 11);

            -- stage 2: the tone the outlines are taken from
            if s_osc = '1' then
                s2_l <= v_sum(10 downto 1);
            else
                s2_l <= s1_y;
            end if;
            s_avd <= s_avd(11 downto 2) & s_av1;

            -- stage 3: one-pole smoothing along the line, started afresh on every line. The value is
            -- held inverted (h_n), so its difference from the sample and its update are plain sums.
            if s_avd(2) = '1' then
                if s_avd(3) = '0' then
                    h_n <= not (s2_l & "00000");
                else
                    v_h17 := ('0' & s2_l & "00000" & '1') + ('1' & h_n & '1');
                    v_hd  := signed(v_h17(16 downto 1));                      -- sample - value
                    v_h1  := shift_right(v_hd, 1);
                    if s_sht(0) = '1' then v_h1 := shift_right(v_h1, 1); end if;
                    if s_sht(1) = '1' then v_h1 := shift_right(v_h1, 2); end if;
                    if s_sht(2) = '1' then v_h1 := shift_right(v_h1, 4); end if;
                    v_u17 := ('0' & h_n & '1') + (unsigned(not v_h1) & '1');
                    h_n   <= v_u17(15 downto 1);
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Smoothing down the screen: every fourth pixel's value against the same
    -- column on the line above (one stored value a column). The field's tone
    -- range is measured here, and the columns are joined back into a value
    -- for every pixel.
    ---------------------------------------------------------------------------
    p_vs : process(clk)
        variable v_d1 : signed(16 downto 0);
        variable v_v18, v_n18 : unsigned(17 downto 0);
        variable v_sa : unsigned(2 downto 0);
        variable v_t  : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            if s_lt = '1' then
                if s_ln = 0 then s_l0 <= '1'; else s_l0 <= '0'; end if;
            end if;

            -- the column's stored value is asked for one pixel before its sample
            if s_av1 = '0' then
                vs_ra <= (others => '1');
            elsif s_x(1 downto 0) = "10" then
                vs_ra <= s_x(10 downto 2);
            end if;
            vs_qf <= unsigned(vs_q);
            if s_av1 = '1' and s_x(1 downto 0) = "11" then u_a <= '1'; else u_a <= '0'; end if;
            u_b <= u_a;
            u_c <= u_b;
            u_d <= u_c;

            vs_we <= '0';
            if u_b = '1' then
                -- the stored value minus the new sample (twice the line value, which is held inverted)
                v_v18 := ('0' & vs_qf & '1') + ('1' & h_n & '1' & '1');
                vs_nd <= signed(v_v18(17 downto 1));
            end if;
            if u_c = '1' then
                if s_l0 = '1' then
                    v_sa := "000";                             -- the field's first line: the sample itself
                else
                    v_sa := s_sh;
                end if;
                v_d1 := vs_nd;
                if v_sa(0) = '1' then v_d1 := shift_right(v_d1, 1); end if;
                if v_sa(1) = '1' then v_d1 := shift_right(v_d1, 2); end if;
                if v_sa(2) = '1' then v_d1 := shift_right(v_d1, 4); end if;
                v_n18  := ('0' & vs_qf & '1') + (unsigned(not v_d1) & '1');
                vs_new <= v_n18(16 downto 1);
                vs_we  <= '1';
                vs_wa  <= vs_col;
            end if;

            if s_mclr = '1' then
                r_min <= (others => '1');
                r_max <= (others => '0');
            elsif u_d = '1' then
                v_t := vs_new(15 downto 6);
                if v_t > r_max then r_max <= v_t; end if;
                if v_t < r_min then r_min <= v_t; end if;
            end if;

            if u_d = '1' then
                if vs_col = 0 then
                    lp_d <= (others => '0');
                else
                    lp_d <= signed('0' & vs_new(15 downto 4)) - signed('0' & lp_p);
                end if;
                lp_p  <= vs_new(15 downto 4);
                vs_col <= vs_col + 1;
            end if;
            if u_d = '1' and vs_col = 0 then
                lp_acc <= vs_new(15 downto 4) & "00";
            else
                lp_acc <= lp_acc + unsigned(resize(lp_d, 14));
            end if;
            if s_lt = '1' then
                vs_col <= (others => '0');
            end if;
        end if;
    end process;

    p_vsr : process(clk)
    begin
        if rising_edge(clk) then
            if vs_we = '1' then
                r_vs(to_integer(vs_wa)) <= std_logic_vector(vs_new);
            end if;
            vs_q <= r_vs(to_integer(vs_ra));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Levels: up to three thresholds; a change of level counts only once it
    -- has held for the run length. The level stream then carries its own
    -- pixel counter, late by the whole front end.
    ---------------------------------------------------------------------------
    p_th : process(clk)
        variable v_l : unsigned(9 downto 0);
        variable v_s : unsigned(1 downto 0);
    begin
        if rising_edge(clk) then
            v_l := lp_acc(13 downto 4);
            if v_l > s_th1 then m_raw(1) <= '1'; else m_raw(1) <= '0'; end if;
            if v_l > s_th2 then m_raw(2) <= '1'; else m_raw(2) <= '0'; end if;
            if v_l > s_th3 then m_raw(3) <= '1'; else m_raw(3) <= '0'; end if;

            if s_avd(11) = '1' then
                for i in 1 to 3 loop
                    if s_avd(12) = '0' then
                        m_st(i)  <= m_raw(i);
                        m_cnt(i) <= (others => '0');
                    elsif m_raw(i) = m_st(i) then
                        m_cnt(i) <= (others => '0');
                    elsif m_cnt(i) = s_mrun then
                        m_st(i)  <= m_raw(i);
                        m_cnt(i) <= (others => '0');
                    else
                        m_cnt(i) <= m_cnt(i) + 1;
                    end if;
                end loop;
            end if;
            v_s := "00";
            for i in 1 to 3 loop
                if m_st(i) = '1' then
                    v_s := v_s + 1;
                end if;
            end loop;
            f_t <= v_s;

            if s_av1 /= f_av then
                if f_dc = s_fdn then
                    f_av <= s_av1;
                    f_dc <= (others => '0');
                else
                    f_dc <= f_dc + 1;
                end if;
            else
                f_dc <= (others => '0');
            end if;
            if f_av = '1' then
                f_x <= f_x + 1;
            else
                f_x <= (others => '0');
            end if;
            f_avd <= f_av;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The records. On every line, at each cell's centre column, the crossing
    -- below is searched; on a centre line the cell's level and its crossing to
    -- the right are taken.
    ---------------------------------------------------------------------------
    p_fe : process(clk)
        variable v_l2   : unsigned(10 downto 0);
        variable v_q    : std_logic_vector(7 downto 0);
        variable v_code : unsigned(4 downto 0);
        variable v_dir  : std_logic;
        variable v_ch   : boolean;
        variable v_hx   : unsigned(2 downto 0);
        variable v_rw, v_nw : std_logic;
        variable v_rd, v_nd : std_logic_vector(7 downto 0);
        variable v_na   : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            s_tp <= f_t;

            if s_lt = '1' then
                v_l2 := s_ln - 2;
                if s_ln(1 downto 0) = "10" then
                    s_fe_ctr <= s_real;
                    s_fe_sel <= not v_l2(2);
                    s_fe_o   <= "100";
                    if s_ln >= 6 then s_fe_rmw <= s_real; else s_fe_rmw <= '0'; end if;
                else
                    s_fe_ctr <= '0';
                    s_fe_sel <= v_l2(2);
                    s_fe_o   <= '0' & v_l2(1 downto 0);
                    if s_ln >= 3 then s_fe_rmw <= s_real; else s_fe_rmw <= '0'; end if;
                end if;
                s_fe_new <= v_l2(2);
            end if;

            v_rw := '0'; v_nw := '0';
            v_rd := (others => '0'); v_nd := (others => '0'); v_na := (others => '0');
            v_ch := f_t /= s_tp;
            if s_fe_sel = '1' then v_q := s_recb_q; else v_q := s_reca_q; end if;
            if f_av = '1' then
                case f_x(1 downto 0) is
                    when "00" =>
                        s_fe_ra <= f_x(10 downto 2);
                        if v_ch and s_hxa = 0 then s_hxa <= "010"; end if;
                    when "01" =>
                        if v_ch and s_hxa = 0 then s_hxa <= "011"; end if;
                    when "10" =>
                        if s_fe_rmw = '1' then
                            v_code := unsigned(v_q(6 downto 2));
                            v_dir  := v_q(7);
                            if f_free(v_code) and f_t /= unsigned(v_q(1 downto 0)) then
                                v_code := v_code + resize(s_fe_o, 5);
                                if f_t > unsigned(v_q(1 downto 0)) then v_dir := '1'; else v_dir := '0'; end if;
                                v_rw := '1';
                            end if;
                            v_rd := v_dir & std_logic_vector(v_code) & v_q(1 downto 0);
                        end if;
                        if s_fe_ctr = '1' then
                            v_hx := s_hxa;
                            if v_ch and s_hxa = 0 then v_hx := "100"; end if;
                            if f_x(10 downto 2) /= 0 then v_nw := '1'; end if;
                            v_nd := '0' & std_logic_vector(f_hx5(v_hx)) & std_logic_vector(s_ct);
                            v_na := f_x(10 downto 2) - 1;
                            s_ct      <= f_t;
                            s_hxa     <= "000";
                            s_fe_last <= f_x(10 downto 2);
                        end if;
                    when others =>
                        if v_ch and s_hxa = 0 then s_hxa <= "001"; end if;
                end case;
            elsif f_avd = '1' and s_fe_ctr = '1' then
                v_nw := '1';
                v_nd := '0' & std_logic_vector(f_hx5(s_hxa)) & std_logic_vector(s_ct);
                v_na := s_fe_last;
            end if;

            s_reca_we <= '0';
            s_recb_we <= '0';
            if v_rw = '1' then
                if s_fe_sel = '0' then
                    s_reca_we <= '1'; s_reca_wa <= f_x(10 downto 2); s_reca_wd <= v_rd;
                else
                    s_recb_we <= '1'; s_recb_wa <= f_x(10 downto 2); s_recb_wd <= v_rd;
                end if;
            end if;
            if v_nw = '1' then
                if s_fe_new = '0' then
                    s_reca_we <= '1'; s_reca_wa <= v_na; s_reca_wd <= v_nd;
                else
                    s_recb_we <= '1'; s_recb_wa <= v_na; s_recb_wd <= v_nd;
                end if;
            end if;
        end if;
    end process;

    s_reca_ra <= s_fe_ra when (s_fe_rmw = '1' and s_fe_sel = '0') else s_rec_ra;
    s_recb_ra <= s_fe_ra when (s_fe_rmw = '1' and s_fe_sel = '1') else s_rec_ra;
    s_rec_q   <= s_recb_q when s_row(0) = '1' else s_reca_q;

    p_reca : process(clk)
    begin
        if rising_edge(clk) then
            if s_reca_we = '1' then
                r_reca(to_integer(s_reca_wa)) <= s_reca_wd;
            end if;
            s_reca_q <= r_reca(to_integer(s_reca_ra));
        end if;
    end process;

    p_recb : process(clk)
    begin
        if rising_edge(clk) then
            if s_recb_we = '1' then
                r_recb(to_integer(s_recb_wa)) <= s_recb_wd;
            end if;
            s_recb_q <= r_recb(to_integer(s_recb_ra));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The stored line. Pass 1, right to left, five clocks a cell: the word above
    -- moved down, the words above-left and above-right, then the cell's own
    -- crossings; the best is weighed against the candidate carried from the
    -- right and written back. Final pass, left to right, seven clocks a cell:
    -- the candidate carried from the left.
    ---------------------------------------------------------------------------
    p_c : process(clk)
        variable v_d27  : unsigned(26 downto 0);
        variable v_a, v_b, v_kn : signed(21 downto 0);
        variable v_dx, v_dy, v_c8, v_c16, v_xm : signed(13 downto 0);
        variable v_s28  : signed(27 downto 0);
        variable v_t28, v_tx : signed(27 downto 0);
        variable v_ad   : signed(28 downto 0);
        variable v_qr, v_ql, v_rd, v_ru : unsigned(2 downto 0);
        variable v_sd   : std_logic_vector(18 downto 0);
        variable v_dc   : std_logic_vector(5 downto 0);
        variable v_nok  : std_logic;
    begin
        if rising_edge(clk) then
            -- issue
            ta_v <= '0'; ta_ok <= '0'; ta_side <= "00"; ta_mv <= '0';
            ta_first <= '0'; ta_last <= '0'; ta_seed <= '0';
            s_rec_own <= '1';
            s_rec_ra  <= l_ra;
            s_lgo     <= '0';
            v_nok := not s_pskip and not s_row0;

            if s_p1 = '1' then
                case to_integer(s_pq) is
                    when 0 =>
                        s_la_ra   <= s_pc;
                        ta_v      <= not s_pskip;
                        ta_first  <= '1';
                        ta_mv     <= '1';
                        ta_ok     <= v_nok;
                        s_rec_ra  <= s_pc - 1;
                        s_rec_own <= '0';
                        s_pq      <= "001";
                    when 1 =>
                        s_la_ra <= s_pc - 1;
                        ta_v    <= not s_pskip;
                        ta_mv   <= '1';
                        ta_side <= "01";
                        if s_pc /= 0 then ta_ok <= v_nok; end if;
                        s_pq    <= "010";
                    when 2 =>
                        s_la_ra <= s_pc + 1;
                        ta_v    <= not s_pskip;
                        ta_mv   <= '1';
                        ta_side <= "10";
                        if s_pc /= s_ncm1 then ta_ok <= v_nok; end if;
                        s_pq    <= "011";
                    when 3 =>
                        s_la_ra <= s_pc - 1;                  -- rest on a word that is not being written
                        ta_v    <= not s_pskip;
                        ta_seed <= '1';
                        ta_last <= '1';
                        s_pq    <= "100";
                    when others =>
                        s_pskip <= '0';
                        s_pq    <= "000";
                        if s_pc = 0 then
                            s_p1 <= '0';
                        else
                            s_pc <= s_pc - 1;
                        end if;
                end case;
            elsif s_fin = '1' then
                if s_fs = 0 then
                    s_la_ra  <= s_fi;
                    ta_v     <= '1';
                    ta_first <= '1';
                    ta_last  <= '1';
                    ta_ok    <= not s_dry;
                elsif s_fs = 2 then
                    s_la_ra  <= s_fi + 1;                     -- rest on the next word
                end if;
                if s_fs = 6 then
                    s_fs <= "000";
                else
                    s_fs <= s_fs + 1;
                end if;
            end if;

            -- the records: this cell's and the one to its left
            if s_p1 = '1' and s_pq = "011" then
                v_dc := f_dec(s_rec_qr(6 downto 2));
                rc_tc <= rn_tc; rc_hx <= rn_hx; rc_o <= rn_o;
                rn_tc <= s_rec_qr(1 downto 0);
                rn_hx <= unsigned(v_dc(5 downto 3));
                rn_o  <= unsigned(v_dc(2 downto 0));
            end if;

            -- B (the memory's own register) -> C
            tb_v <= ta_v; tb_ok <= ta_ok; tb_side <= ta_side; tb_mv <= ta_mv;
            tb_first <= ta_first; tb_last <= ta_last; tb_seed <= ta_seed;
            c_x   <= signed(s_la_q(13 downto 0));
            c_y   <= signed(s_la_q(27 downto 14));
            c_dh  <= unsigned(s_la_q(50 downto 28));
            c_val <= s_la_q(51) and tb_ok;
            c_ins <= s_la_q(52);
            c_vyc <= unsigned(s_la_q(55 downto 53));
            tc_v <= tb_v; tc_side <= tb_side; tc_mv <= tb_mv;
            tc_first <= tb_first; tc_last <= tb_last; tc_seed <= tb_seed;

            -- C -> D: the vector as the cell sees it, and what its squared length loses
            v_d27 := c_dh & (f_sq16(std_logic_vector(c_x(2 downto 0))) + f_sq16(std_logic_vector(c_y(2 downto 0))));
            -- (the loss a + b + k is held negated, so the next stage is a plain sum:
            --  -(a + b + k) = not a + not b + (2 - k), with k = -1024 or -256 for a row down
            --  and -256 or -224 for a cell across)
            v_a := (others => '0'); v_b := (others => '0');
            v_dx := (others => '0'); v_dy := (others => '0');
            if tc_mv = '1' then
                if s_il = '1' then
                    v_a  := shift_left(resize(c_y, 22), 6);
                    v_dy := to_signed(32, 14);
                else
                    v_a  := shift_left(resize(c_y, 22), 5);
                    v_dy := to_signed(16, 14);
                end if;
            end if;
            case tc_side is
                when "01" =>
                    v_b  := shift_left(resize(c_x, 22), 5);
                    v_dx := to_signed(-16, 14);
                when "10" =>
                    v_b  := shift_left(resize(not c_x, 22), 5);      -- -(x << 5) = (not x << 5) + 32
                    v_dx := to_signed(16, 14);
                when others =>
                    null;
            end case;
            if tc_mv = '1' and s_il = '1' then
                case tc_side is
                    when "01"   => v_kn := to_signed(1282, 22);
                    when "10"   => v_kn := to_signed(1250, 22);
                    when others => v_kn := to_signed(1026, 22);
                end case;
            elsif tc_mv = '1' then
                case tc_side is
                    when "01"   => v_kn := to_signed(514, 22);
                    when "10"   => v_kn := to_signed(482, 22);
                    when others => v_kn := to_signed(258, 22);
                end case;
            else
                case tc_side is
                    when "01"   => v_kn := to_signed(258, 22);
                    when "10"   => v_kn := to_signed(226, 22);
                    when others => v_kn := to_signed(2, 22);
                end case;
            end if;
            d_vn  <= (not v_a) + (not v_b) + v_kn;
            d_x   <= c_x + v_dx;
            d_y   <= c_y - v_dy;
            d_d   <= v_d27;
            d_val <= c_val;
            d_ins <= c_ins;
            d_vyc <= c_vyc;
            td_v <= tc_v; td_first <= tc_first; td_last <= tc_last; td_seed <= tc_seed;
            td_mv <= tc_mv;

            -- D -> E: the candidate (or the cell's own crossing)
            if td_seed = '1' then
                e_s   <= resize(s_sd2, 27);
                e_x   <= resize(s_sx, 14);
                e_y   <= resize(s_sy, 14);
                e_val <= s_shas;
            else
                v_s28 := signed(resize(d_d, 28)) + resize(d_vn, 28);
                e_s   <= unsigned(v_s28(26 downto 0));
                e_x   <= d_x;
                e_y   <= d_y;
                e_val <= d_val;
            end if;
            e_ins <= d_ins;
            e_vyc <= d_vyc;
            te_v <= td_v; te_first <= td_first; te_last <= td_last; te_seed <= td_seed;

            -- E -> the candidate carried along the row. Each of the cell's candidates
            -- takes its place if nearer; after the last the word is written and the
            -- carried one is stepped a cell on.
            if s_l2r = '1' then
                v_c8  := to_signed(-8, 14);
                v_c16 := to_signed(-16, 14);
            else
                v_c8  := to_signed(8, 14);
                v_c16 := to_signed(16, 14);
            end if;
            v_xm  := k_x + v_c8;
            v_t28 := shift_left(resize(v_xm, 28), 5);
            v_tx  := v_t28 xor (27 downto 0 => s_l2r);
            v_ad  := signed('0' & k_s & '1') + (v_tx & s_l2r);
            if tf_last = '1' then
                k_x <= k_x + v_c16;
                k_s <= unsigned(v_ad(27 downto 1));
            elsif te_v = '1' and e_val = '1' and (k_val = '0' or e_s < k_s) then
                k_x <= e_x; k_y <= e_y; k_s <= e_s; k_val <= '1';
            end if;
            if te_v = '1' and te_first = '1' then
                p_ins <= e_ins;
                p_vyc <= e_vyc;
            end if;
            tf_last <= te_last and te_v;
            s_la_we <= te_last and te_v and not s_dry;
            s_cmb   <= te_last and te_v and s_finp;
            if s_la_we = '1' then
                if s_l2r = '1' then
                    s_wc <= s_wc + 1;
                else
                    s_wc <= s_wc - 1;
                end if;
            end if;

            -- the cell's own crossings: nearest arm each way (as the cell's first candidate reaches D)
            if td_v = '1' and td_first = '1' and td_mv = '1' then
                v_qr := rc_hx;
                v_ql := "000";
                if rn_hx /= 0 and s_pc /= 0 then
                    v_ql := to_unsigned(5, 3) - rn_hx;
                end if;
                if v_qr /= 0 and (v_ql = 0 or v_qr <= v_ql) then
                    sh_q <= v_qr; sh_n <= '0';
                elsif v_ql /= 0 then
                    sh_q <= v_ql; sh_n <= '1';
                else
                    sh_q <= "000"; sh_n <= '0';
                end if;
                v_rd := rc_o;
                v_ru := "000";
                if d_vyc /= 0 and s_row0 = '0' then
                    v_ru := to_unsigned(5, 3) - d_vyc;
                end if;
                if v_rd /= 0 and (v_ru = 0 or v_rd <= v_ru) then
                    sv_r <= v_rd; sv_n <= '0';
                elsif v_ru /= 0 then
                    sv_r <= v_ru; sv_n <= '1';
                else
                    sv_r <= "000"; sv_n <= '0';
                end if;
                ws1_ins <= rc_tc(0);
                ws1_vyc <= rc_o;
            end if;
            v_sd := f_seed(s_il & std_logic_vector(sh_q) & std_logic_vector(sv_r));
            if sh_n = '1' then
                s_sx <= -signed(resize(unsigned(v_sd(18 downto 15)), 6));
            else
                s_sx <= signed(resize(unsigned(v_sd(18 downto 15)), 6));
            end if;
            if sv_n = '1' then
                s_sy <= -signed(resize(unsigned(v_sd(14 downto 10)), 7));
            else
                s_sy <= signed(resize(unsigned(v_sd(14 downto 10)), 7));
            end if;
            s_sd2 <= unsigned(v_sd(9 downto 0));
            if sh_q /= 0 or sv_r /= 0 then s_shas <= '1'; else s_shas <= '0'; end if;
            ws2_ins <= ws1_ins;
            ws2_vyc <= ws1_vyc;
            if te_seed = '1' then
                ws3_ins <= ws2_ins;
                ws3_vyc <= ws2_vyc;
            end if;

            -- the row's two passes
            if s_fin = '1' and s_fs = 6 then
                if s_fi = s_ncm1 then
                    s_fin  <= '0';
                    s_finp <= '0';
                    if signed(resize(s_rlast, 10)) > s_frr then
                        s_p1    <= '1';
                        s_pc    <= s_ncm1 + 1;
                        s_pq    <= "000";
                        s_pskip <= '1';
                        s_row   <= unsigned(s_frr(8 downto 0)) + 1;
                        s_row0  <= s_frr(9);
                        s_l2r   <= '0';
                        s_wc    <= s_ncm1;
                        k_val   <= '0';
                        s_lgo   <= '1';
                        s_lst   <= '1';
                        s_dry   <= '0';                       -- pass 1 writes (the dry pass before row 0 did not)
                    end if;
                else
                    s_fi <= s_fi + 1;
                end if;
            end if;
            if s_ftrig = '1' then
                s_lst <= '0';
                s_p1  <= '0';
                if s_frow <= signed(resize(s_rlast, 10)) then
                    s_fin  <= '1';
                    s_fi   <= (others => '0');
                    s_fs   <= "000";
                    s_dry  <= s_frow(9);
                    s_finp <= not s_frow(9);
                    s_frr  <= s_frow;
                    s_l2r  <= '1';
                    s_wc   <= (others => '0');
                    k_val  <= '0';
                end if;
            end if;
            if s_lt = '1' and s_ln(1 downto 0) = "10" then
                s_lst <= '0';                                 -- the row's lists close at the line start
            end if;
            if s_fld = '1' then
                s_p1  <= '0';
                s_fin <= '0';
                s_lst <= '0';
            end if;
        end if;
    end process;

    s_la_wd <= std_logic_vector(p_vyc) & p_ins & k_val & std_logic_vector(k_s(26 downto 4))
               & std_logic_vector(k_y) & std_logic_vector(k_x) when s_l2r = '1' else
               std_logic_vector(ws3_vyc) & ws3_ins & k_val & std_logic_vector(k_s(26 downto 4))
               & std_logic_vector(k_y) & std_logic_vector(k_x);

    p_line : process(clk)
    begin
        if rising_edge(clk) then
            if s_la_we = '1' then
                r_line(to_integer(s_wc)) <= s_la_wd;
            end if;
            s_la_q <= r_line(to_integer(s_la_ra));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Remembered crossings. Each column, each row: the two oldest live heights
    -- are read; one this frame has found again (same direction, near) or one
    -- the beam has left behind is retired; the nearest of what is left is the
    -- column's offer; this row's own crossing joins the new list. A column
    -- holds eight heights, so past its first a crossing is taken only below a
    -- stretch of empty rows: those are the ones the rows above them need, and
    -- crossings packed close together stand in for each other.
    ---------------------------------------------------------------------------
    p_l1 : process(clk)
        variable v_h    : unsigned(2 downto 0);
        variable v_co, v_cn : unsigned(3 downto 0);
        variable v_e    : std_logic_vector(11 downto 0);
        variable v_n, v_nc, v_t, v_u : signed(12 downto 0);
        variable v_nn   : unsigned(10 downto 0);
        variable v_om1  : signed(3 downto 0);
        variable v_exp, v_win : std_logic;
        variable v_wa   : unsigned(12 downto 0);
        variable v_rc   : unsigned(1 downto 0);
        variable v_a0, v_a1, v_new, v_hs : boolean;
        variable v_w    : unsigned(12 downto 0);
        variable v_dc   : std_logic_vector(5 downto 0);
        variable v_2m   : unsigned(8 downto 0);
        variable v_gn   : unsigned(4 downto 0);
        variable v_fit  : boolean;
        variable v_cs   : unsigned(4 downto 0);
    begin
        if rising_edge(clk) then
            s_bk_we  <= '0';
            s_ent_we <= '0';
            s_rec_own_d <= s_rec_own;
            s_rec_own_r <= s_rec_own_d;
            s_rec_qr    <= s_rec_q;                            -- the record memory's word, held in fabric before any use

            -- the column's counts (loaded in step 2), summed and tested ahead of step 9.
            -- A new entry's slot is head + old count + new count whatever is dropped; it has room
            -- if old + new - dropped is under 8.
            v_cs := resize(l_cnto, 5) + resize(l_cntn, 5);
            if v_cs(4 downto 3) = "00" then l_f0 <= '1'; else l_f0 <= '0'; end if;
            if v_cs = 8 then l_f1 <= '1'; else l_f1 <= '0'; end if;
            if v_cs = 9 then l_f2 <= '1'; else l_f2 <= '0'; end if;
            l_hs  <= l_head + l_cnto(2 downto 0) + l_cntn(2 downto 0);
            l_cn1 <= l_cntn + 1;
            if l_cnto /= 0 then l_a0 <= '1'; else l_a0 <= '0'; end if;
            if l_cnto >= 2 then l_a1 <= '1'; else l_a1 <= '0'; end if;
            -- the gap rule: a further crossing in a column only after it has been empty for a while
            if l_cntn = 0 or (l_gap >= s_g1 and l_cntn(3 downto 2) = "00") or l_gap >= s_g2 then
                l_gok <= '1';
            else
                l_gok <= '0';
            end if;
            if l_gap = 31 then l_gp1 <= l_gap; else l_gp1 <= l_gap + 1; end if;

            -- one entry against this row (entry 0 in step 7, entry 1 in step 8).
            -- t = its line - the row's centre line - 1, registered a step ahead
            if l_st = 7 then v_e := l_e1; else v_e := l_e0; end if;
            v_n   := signed(resize(unsigned(v_e(10 downto 0)), 13));
            v_nc  := signed(resize(s_row & "10", 13));
            l_t   <= v_n + not v_nc;
            l_ed  <= v_e(11);
            v_t   := l_t;
            v_om1 := signed(resize(l_o, 4)) - 1;
            v_u   := v_t - resize(v_om1, 13);                     -- its line - this row's own crossing
            v_nn  := (s_row & "10") + resize(l_o, 11);
            v_exp := '0';
            v_win := '0';
            if s_il = '1' then
                if v_t < -13 then v_exp := '1'; end if;           -- the beam has left it behind
                if v_u(12 downto 4) = "000000000" or v_u(12 downto 4) = "111111111" then v_win := '1'; end if;
            else
                if v_t < -29 then v_exp := '1'; end if;
                if v_u(12 downto 5) = "00000000" or v_u(12 downto 5) = "11111111" then v_win := '1'; end if;
            end if;
            v_wa := unsigned(v_t(11 downto 0) xor (11 downto 0 => v_t(12))) & '1';   -- |2 (line - centre) - 1|

            if s_lst = '0' then
                l_run <= '0';
            elsif s_lgo = '1' then
                l_run <= '1';
                l_st  <= (others => '0');
                l_m   <= s_nkm1;
                l_m2  <= s_m20;
            elsif l_run = '1' then
                case to_integer(l_st) is
                    when 0 =>
                        s_bk_ra <= l_m;
                        l_ra    <= l_m & '0';
                        l_rok   <= '0';
                        l_st    <= l_st + 1;
                    when 1 =>
                        l_st <= l_st + 1;
                    when 2 =>
                        v_h  := unsigned(s_bk_q(2 downto 0));
                        v_co := unsigned(s_bk_q(6 downto 3));
                        v_cn := unsigned(s_bk_q(10 downto 7));
                        if s_row0 = '1' then
                            l_head <= v_h + v_co(2 downto 0);
                            l_cnto <= v_cn;
                            l_cntn <= (others => '0');
                            l_gap  <= (others => '0');
                        else
                            l_head <= v_h;
                            l_cnto <= v_co;
                            l_cntn <= v_cn;
                            l_gap  <= unsigned(s_bk_q(15 downto 11));
                        end if;
                        l_st <= l_st + 1;
                    when 3 =>
                        s_ent_ra <= l_m & l_head;
                        l_st <= l_st + 1;
                    when 4 =>
                        s_ent_ra <= l_m & (l_head + 1);
                        l_st <= l_st + 1;
                    when 5 =>
                        l_e0 <= s_ent_q;
                        l_st <= l_st + 1;
                    when 6 =>
                        l_e1 <= s_ent_q;
                        if l_rok = '1' then
                            l_st <= l_st + 1;
                        end if;
                    when 7 =>
                        l_x0 <= v_exp;
                        if v_win = '1' and l_ed = l_dir then l_m0 <= '1'; else l_m0 <= '0'; end if;
                        l_n0 <= v_t(12);
                        l_w0 <= v_wa;
                        l_st <= l_st + 1;
                    when 8 =>
                        l_x1 <= v_exp;
                        if v_win = '1' and l_ed = l_dir then l_m1 <= '1'; else l_m1 <= '0'; end if;
                        l_w1 <= v_wa;
                        l_st <= l_st + 1;
                    when 9 =>
                        v_a0  := l_a0 = '1';
                        v_a1  := l_a1 = '1';
                        v_new := l_new = '1';
                        if v_a1 and v_new and l_m1 = '1' then
                            v_rc := "10";
                        elsif v_a0 and v_new and l_m0 = '1' then
                            v_rc := "01";
                        elsif v_a1 and l_x0 = '1' and l_x1 = '1' then
                            v_rc := "10";
                        elsif v_a0 and l_x0 = '1' then
                            v_rc := "01";
                        else
                            v_rc := "00";
                        end if;
                        v_hs := false;
                        v_w  := l_w0;
                        case v_rc is
                            when "00" =>
                                v_hs := v_a0;
                                if v_a1 and l_n0 = '1' and l_w1 < l_w0 then
                                    v_w := l_w1;
                                end if;
                            when "01" =>
                                v_hs := v_a1;
                                v_w  := l_w1;
                            when others =>
                                null;
                        end case;
                        if v_hs then l_has <= '1'; else l_has <= '0'; end if;
                        l_w <= v_w;
                        v_h  := l_head + resize(v_rc, 3);
                        v_co := l_cnto - resize(v_rc, 4);
                        v_cn := l_cntn;
                        v_fit := l_f0 = '1' or (l_f1 = '1' and v_rc /= "00") or (l_f2 = '1' and v_rc = "10");
                        if v_new and v_fit and l_gok = '1' then
                            s_ent_we <= '1';
                            v_cn := l_cn1;
                        end if;
                        s_ent_wa <= l_m & l_hs;
                        s_ent_wd <= l_dir & std_logic_vector(v_nn);
                        s_bk_we <= '1';
                        s_bk_wa <= l_m;
                        if v_new then
                            v_gn := (others => '0');
                        else
                            v_gn := l_gp1;
                        end if;
                        s_bk_wd <= std_logic_vector(v_gn) & std_logic_vector(v_cn) & std_logic_vector(v_co) & std_logic_vector(v_h);
                        l_st <= l_st + 1;
                    when others =>
                        -- an offer goes to the squarer (s_sq_fire) as the column is left
                        if l_has = '0' or sq_busy = '0' then
                            if l_m = 0 then
                                l_run <= '0';
                            else
                                v_2m := (l_m & '0') - 1;
                                l_m  <= l_m - 1;
                                l_m2 <= l_m2 - resize(v_2m, 16);
                                l_st <= (others => '0');
                            end if;
                        end if;
                end case;
                if l_st >= 4 and l_rok = '0' and s_rec_own_r = '1' then
                    v_dc  := f_dec(s_rec_qr(6 downto 2));
                    l_o   <= unsigned(v_dc(2 downto 0));
                    if v_dc(2 downto 0) /= "000" then l_new <= '1'; else l_new <= '0'; end if;
                    l_dir <= s_rec_qr(7);
                    l_rok <= '1';
                end if;
            end if;
        end if;
    end process;

    p_bk : process(clk)
    begin
        if rising_edge(clk) then
            if s_bk_we = '1' then
                r_bk(to_integer(s_bk_wa)) <= s_bk_wd;
            end if;
            s_bk_q <= r_bk(to_integer(s_bk_ra));
        end if;
    end process;

    p_ent : process(clk)
    begin
        if rising_edge(clk) then
            if s_ent_we = '1' then
                r_ent(to_integer(s_ent_wa)) <= s_ent_wd;
            end if;
            s_ent_q <= r_ent(to_integer(s_ent_ra));
        end if;
    end process;

    -- the offer's distance squared, one bit a clock
    s_sq_fire <= '1' when (s_lst = '1' and s_lgo = '0' and l_run = '1' and l_st >= 10
                           and l_has = '1' and sq_busy = '0') else '0';

    p_sq : process(clk)
        variable v_p : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            s_bl_new <= '0';
            if s_il = '1' then
                if l_w(12 downto 10) /= "000" then v_p := (others => '1'); else v_p := l_w(9 downto 0) & "00"; end if;
            else
                if l_w(12 downto 11) /= "00" then v_p := (others => '1'); else v_p := l_w(10 downto 0) & '0'; end if;
            end if;
            if s_lst = '0' then
                sq_busy <= '0';
                sq_cnt  <= (others => '0');
            elsif s_sq_fire = '1' then
                sq_p    <= v_p;
                sq_b    <= v_p;
                sq_acc  <= (others => '0');
                sq_cnt  <= to_unsigned(12, 4);
                sq_busy <= '1';
                sq_m    <= l_m;
                sq_m2   <= l_m2;
            elsif sq_cnt /= 0 then
                if sq_b(11) = '1' then
                    sq_acc <= shift_left(sq_acc, 1) + resize(sq_p, 24);
                else
                    sq_acc <= shift_left(sq_acc, 1);
                end if;
                sq_b   <= sq_b(10 downto 0) & '0';
                sq_cnt <= sq_cnt - 1;
            elsif sq_busy = '1' then
                if s_bl_free = '1' then
                    s_bl_new <= '1';
                    sq_busy  <= '0';
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The envelope. One parabola per column (its height here, plus the column's
    -- place squared, so the value at cell 0 is the height itself). Built right
    -- to left on a stack: each entry carries the cell where the entry beneath
    -- it takes over, found by one short division (none for a gap of one, two
    -- or four columns); an entry that takes over no later than the one above it
    -- is hidden and goes. Read out left to right in
    -- step with the final pass: one running value, stepped a cell at a time and
    -- corrected by the division's remainder where the next parabola takes over
    -- (decided in a cell's first clock, done in its second).
    ---------------------------------------------------------------------------
    s_bl_free <= '1' when (b_st = "000" and ec_pend = '0' and s_bl_new = '0') else '0';
    -- the stack is written from the top-of-stack registers, the clock after a push has loaded them
    s_stk_wd  <= "0000000" & std_logic_vector(eb_z) & std_logic_vector(eb_m) & std_logic_vector(eb_h);

    p_bl : process(clk)
        variable v_p26  : unsigned(25 downto 0);
        variable v_pn   : signed(24 downto 0);
        variable v_pg9  : unsigned(8 downto 0);
        variable v_pg   : unsigned(7 downto 0);
        variable v_n17  : unsigned(16 downto 0);
        variable v_dv   : unsigned(8 downto 0);
        variable v_dd   : unsigned(9 downto 0);
        variable v_gr   : unsigned(7 downto 0);
        variable v_easy : boolean;
        variable v_h    : unsigned(23 downto 0);
        variable v_i11  : unsigned(10 downto 0);
        variable v_stp  : signed(16 downto 0);
        variable v_b    : unsigned(23 downto 0);
        variable v_ci   : std_logic;
        variable v_s25  : unsigned(24 downto 0);
    begin
        if rising_edge(clk) then
            s_stk_we <= '0';
            -- the candidate's column and height are held inverted (ecn_m, ecn_h), so every difference
            -- against them is a plain sum
            v_p26 := ('0' & eb_h & '1') + ('1' & ecn_h & '1');
            v_pn  := signed(v_p26(25 downto 1));                       -- top's height - candidate's
            v_pg9 := (eb_m & '1') + (ecn_m & '1');
            v_pg  := v_pg9(8 downto 1);                                -- top's column - candidate's
            v_n17 := unsigned(pn(23 downto 7));
            v_easy := pg = 1 or pg = 2 or pg = 4;

            if s_bl_new = '1' then
                ecn_m   <= not sq_m;
                v_h     := resize(sq_acc(23 downto 3), 24) + resize(sq_m2 & "0000001", 24);
                ecn_h   <= not v_h;
                ec_pend <= '1';
                if sp = 0 then
                    ec_z <= (others => '1');
                    b_st <= "110";
                else
                    b_st <= "001";
                end if;
            end if;

            -- the divider: one quotient bit a clock
            v_dv := dv_r & dv_n(8);
            v_dd := ('0' & v_dv) - ("00" & pg);
            if b_st = "011" or rf = "101" then
                if v_dd(9) = '0' then
                    dv_r <= v_dd(7 downto 0);
                else
                    dv_r <= v_dv(7 downto 0);
                end if;
                dv_q   <= dv_q(7 downto 0) & (not v_dd(9));
                dv_n   <= dv_n(7 downto 0) & '0';
                dv_cnt <= dv_cnt - 1;
            end if;
            if b_st = "010" or rf = "100" then
                dv_n   <= v_n17(8 downto 0);
                dv_cnt <= to_unsigned(9, 4);
                if pg = 1 then
                    dv_q <= v_n17(8 downto 0);
                    dv_r <= (others => '0');
                elsif pg = 2 then
                    dv_q <= v_n17(9 downto 1);
                    dv_r <= "0000000" & v_n17(0);
                elsif pg = 4 then
                    dv_q <= v_n17(10 downto 2);
                    dv_r <= "000000" & v_n17(1 downto 0);
                else
                    dv_r <= v_n17(16 downto 9);
                end if;
                if v_n17(16 downto 9) >= pg then dv_ovf <= '1'; else dv_ovf <= '0'; end if;
            end if;

            -- build (pass 1)
            if s_ftrig = '0' then
                case b_st is
                    when "000" =>
                        if ec_pend = '1' and s_lst = '1' then
                            if sp = 0 then
                                ec_z <= (others => '1');
                                b_st <= "110";
                            else
                                b_st <= "001";
                            end if;
                        end if;
                    when "001" =>                                  -- against the top of the stack
                        pn <= v_pn;
                        pg <= v_pg;
                        s_stk_ra <= sp - 2;
                        b_st <= "010";
                    when "010" =>
                        if pn(24) = '1' then                       -- never the lower one on screen
                            ec_pend <= '0';
                            b_st    <= "000";
                        elsif v_easy then
                            b_st <= "100";
                        else
                            b_st <= "011";
                        end if;
                    when "011" =>
                        if dv_cnt = 1 then
                            b_st <= "100";
                        end if;
                    when "100" =>                                  -- the cell where the top takes over
                        if dv_ovf = '1' or dv_q >= 510 then
                            ec_z <= (others => '1');
                        else
                            ec_z <= dv_q + 1;
                        end if;
                        b_st <= "101";
                    when "101" =>
                        if ec_z >= eb_z then                       -- the top is hidden: it goes
                            eb_m <= unsigned(s_stk_q(31 downto 24));
                            eb_h <= unsigned(s_stk_q(23 downto 0));
                            eb_z <= unsigned(s_stk_q(40 downto 32));
                            sp   <= sp - 1;
                            if sp = 1 then
                                ec_z <= (others => '1');
                                b_st <= "110";
                            else
                                b_st <= "001";
                            end if;
                        else
                            b_st <= "110";
                        end if;
                    when "110" =>                                  -- push (the memory is written next clock)
                        s_stk_we <= '1';
                        s_stk_wa <= sp;
                        eb_m <= not ecn_m; eb_h <= not ecn_h; eb_z <= ec_z;
                        sp   <= sp + 1;
                        ec_pend <= '0';
                        b_st <= "000";
                    when others =>
                        b_st <= "000";
                end case;
            end if;

            -- the running value's one adder: the take-over's correction in the slot's second clock,
            -- the step to the next cell in its last (after the combination has read the value)
            v_i11 := ("00" & s_fi(8 downto 1) & '1') + ("11" & ecn_m & '1');
            s_inc <= signed(v_i11(10 downto 1));                       -- cell / 2 - the parabola's column
            v_stp := s_inc & s_fi(0) & "100000";
            if s_fs(2) = '1' then
                v_b  := unsigned(resize(v_stp, 24));
                v_ci := '0';
            else
                v_b  := not resize(corr, 24);
                v_ci := '1';
            end if;
            v_s25 := (s_e & '1') + (v_b & v_ci);

            -- read-out (final pass): fetch the next parabola, find what the running
            -- value loses where it takes over
            if s_scan = '1' then
                v_gr := pg - dv_r;
                case rf is
                    when "001" =>
                        rf <= "010";
                    when "010" =>
                        eb_m <= unsigned(s_stk_q(31 downto 24));
                        eb_h <= unsigned(s_stk_q(23 downto 0));
                        eb_z <= unsigned(s_stk_q(40 downto 32));
                        rf   <= "011";
                    when "011" =>
                        pn <= v_pn;
                        pg <= v_pg;
                        rf <= "100";
                    when "100" =>
                        if v_easy then rf <= "110"; else rf <= "101"; end if;
                    when "101" =>
                        if dv_cnt = 1 then rf <= "110"; end if;
                    when "110" =>
                        corr <= (v_gr & "0000000") - resize(unsigned(pn(6 downto 0)), 16);
                        s_ci <= ec_z;
                        rf   <= "111";
                    when "111" =>
                        if s_ci <= s_fi then                       -- its cell has gone by: one cell later
                            corr <= corr + (resize(pg, 9) & "0000000");
                            s_ci <= s_ci + 1;
                        else
                            s_nrdy <= '1';
                            rf     <= "000";
                        end if;
                    when others =>
                        null;
                end case;

                if s_fin = '1' then
                    if s_fs = 0 then
                        -- does the next parabola take over at this cell?
                        if s_cur_ok = '1' and s_nxt_ok = '1' and s_nrdy = '1' and s_ci = s_fi then
                            s_swf <= '1';
                        else
                            s_swf <= '0';
                        end if;
                    end if;
                    if s_fs = 1 and s_swf = '1' then
                        s_e    <= v_s25(24 downto 1);
                        ecn_m  <= not eb_m; ecn_h <= not eb_h; ec_z <= eb_z;
                        s_nrdy <= '0';
                        if sps /= 0 then
                            s_stk_ra <= sps - 1;
                            sps <= sps - 1;
                            rf  <= "001";
                        else
                            s_nxt_ok <= '0';
                        end if;
                    end if;
                    if s_fs = 6 then
                        s_e <= v_s25(24 downto 1);
                    end if;
                end if;
            end if;

            -- a row begins / its final pass begins
            if s_lgo = '1' then
                sp       <= (others => '0');
                ec_pend  <= '0';
                b_st     <= "000";
                rf       <= "000";
                s_nrdy   <= '0';
                s_scan   <= '0';
                s_stk_ra <= (others => '1');
            end if;
            if s_ftrig = '1' then
                b_st    <= "000";
                ec_pend <= '0';
                rf      <= "000";
                s_nrdy  <= '0';
                s_swf   <= '0';
                s_scan  <= not s_frow(9);
                ecn_m <= not eb_m; ecn_h <= not eb_h; ec_z <= eb_z;
                s_e  <= eb_h;
                if sp /= 0 then s_cur_ok <= '1'; else s_cur_ok <= '0'; end if;
                if sp >= 2 then
                    s_nxt_ok <= '1';
                    s_stk_ra <= sp - 2;
                    sps      <= sp - 2;
                    rf       <= "001";
                else
                    s_nxt_ok <= '0';
                end if;
            end if;
            if s_fld = '1' then
                s_scan <= '0';
            end if;
        end if;
    end process;

    p_stk : process(clk)
    begin
        if rising_edge(clk) then
            if s_stk_we = '1' then
                r_stk(to_integer(s_stk_wa)) <= s_stk_wd;
            end if;
            s_stk_q <= r_stk(to_integer(s_stk_ra));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The smaller of the two fields, its square root (two units, alternate
    -- cells, one bit a clock, thirteen bits: distances past 2,047 px are held
    -- there), the phase, the result row.
    -- Grow: once the root has reached the set distance its remaining steps are
    -- only counted, so each further doubling of the distance adds that
    -- distance again (rings widen with distance).
    ---------------------------------------------------------------------------
    p_sqrt : process(clk)
        variable v_e8   : unsigned(26 downto 0);
        variable v_selb : boolean;
        variable v_rp   : unsigned(14 downto 0);
        variable v_df   : unsigned(15 downto 0);
        variable v_gb   : std_logic;
        variable v_sel  : unsigned(26 downto 0);
    begin
        if rising_edge(clk) then
            v_e8   := s_e & "000";
            -- is the envelope the smaller? Decided a clock ahead of the load, against the stored line's
            -- kept value and the candidate that may be taking its place in that clock
            if (e_val = '0' or v_e8 < e_s) and (k_val = '0' or v_e8 < k_s) then
                q_lt <= '1';
            else
                q_lt <= '0';
            end if;
            v_selb := s_cur_ok = '1' and q_lt = '1';
            for u in 0 to 1 loop
                q_done(u) <= '0';
                case s_gk is
                    when "0100" => v_gb := q_root(u)(3);
                    when "0101" => v_gb := q_root(u)(4);
                    when "0110" => v_gb := q_root(u)(5);
                    when "0111" => v_gb := q_root(u)(6);
                    when "1000" => v_gb := q_root(u)(7);
                    when "1001" => v_gb := q_root(u)(8);
                    when "1010" => v_gb := q_root(u)(9);
                    when "1011" => v_gb := q_root(u)(10);
                    when others => v_gb := '0';
                end case;
                if s_cmb = '1' and ((u = 0 and s_wc(0) = '0') or (u = 1 and s_wc(0) = '1')) then
                    if v_selb then
                        v_sel := v_e8;
                    else
                        v_sel := k_s;
                    end if;
                    if v_sel(26) = '1' then
                        q_d(u) <= (others => '1');
                    else
                        q_d(u) <= v_sel(25 downto 0);
                    end if;
                    q_r(u)    <= (others => '0');
                    q_root(u) <= (others => '0');
                    q_cnt(u)  <= to_unsigned(13, 4);
                    q_j(u)    <= (others => '0');
                    q_frz(u)  <= '0';
                    q_ins(u)  <= p_ins;
                    q_far(u)  <= not (k_val or s_cur_ok);
                elsif q_cnt(u) /= 0 then
                    if q_frz(u) = '1' then
                        q_j(u) <= q_j(u) + 1;
                    else
                        v_rp := q_r(u)(12 downto 0) & q_d(u)(25 downto 24);
                        v_df := ('0' & v_rp) - ('0' & q_root(u) & "01");
                        if v_df(15) = '0' then
                            q_r(u) <= v_df(13 downto 0);
                        else
                            q_r(u) <= v_rp(13 downto 0);
                        end if;
                        q_root(u) <= q_root(u)(11 downto 0) & (not v_df(15));
                        q_d(u)    <= q_d(u)(23 downto 0) & "00";
                        if s_gon = '1' and v_gb = '1' then
                            q_frz(u) <= '1';
                        end if;
                    end if;
                    q_cnt(u) <= q_cnt(u) - 1;
                    if q_cnt(u) = 1 then
                        q_done(u) <= '1';
                    end if;
                end if;
            end loop;
        end if;
    end process;

    p_scale : process(clk)
        variable v_r, v_u : unsigned(13 downto 0);
        variable v_jp   : unsigned(3 downto 0);
        variable v_sum  : unsigned(21 downto 0);
        variable v_ph   : unsigned(10 downto 0);
        variable v_ld   : boolean;
        variable v_i, v_f, v_z : std_logic;
    begin
        if rising_edge(clk) then
            s_res_we <= '0';
            v_ld := false;
            v_r := (others => '0'); v_i := '0'; v_f := '0'; v_z := '0'; v_jp := (others => '0');
            if q_done(0) = '1' then
                v_ld := true; v_r := '0' & q_root(0); v_i := q_ins(0); v_f := q_far(0); v_z := q_frz(0); v_jp := q_j(0) + 1;
            elsif q_done(1) = '1' then
                v_ld := true; v_r := '0' & q_root(1); v_i := q_ins(1); v_f := q_far(1); v_z := q_frz(1); v_jp := q_j(1) + 1;
            end if;

            -- Grow: the counted steps take the place of the root's top bits
            v_u := v_r;
            if v_z = '1' then
                case s_gk is
                    when "0100" => v_u(13 downto 4)  := "000000" & v_jp;
                    when "0101" => v_u(13 downto 5)  := "00000" & v_jp;
                    when "0110" => v_u(13 downto 6)  := "0000" & v_jp;
                    when "0111" => v_u(13 downto 7)  := "000" & v_jp;
                    when "1000" => v_u(13 downto 8)  := "00" & v_jp;
                    when "1001" => v_u(13 downto 9)  := '0' & v_jp;
                    when "1010" => v_u(13 downto 10) := v_jp;
                    when "1011" => v_u(13 downto 11) := v_jp(2 downto 0);
                    when others => null;
                end case;
            end if;

            -- the last step's sum is the phase
            if z_b(7) = '1' then
                v_sum := shift_left(z_acc, 1) + resize(z_r, 22);
            else
                v_sum := shift_left(z_acc, 1);
            end if;
            if z_cnt = 1 then
                case s_oct is
                    when "000"  => v_ph := v_sum(19 downto 9);
                    when "001"  => v_ph := v_sum(18 downto 8);
                    when "010"  => v_ph := v_sum(17 downto 7);
                    when "011"  => v_ph := v_sum(16 downto 6);
                    when others => v_ph := v_sum(15 downto 5);
                end case;
                if z_far = '1' then
                    v_ph := (others => '0');
                elsif z_ins = '1' then
                    v_ph := unsigned(-signed(v_ph));
                end if;
                s_res_we <= '1';
                s_res_wa <= s_frr(0) & s_rc;
                s_res_wd <= z_ins & std_logic_vector(v_ph);
            end if;
            if s_res_we = '1' then
                s_rc <= s_rc + 1;
            end if;

            -- the multiplier's top bit is always set, so its first step is the load itself
            if v_ld then
                z_r   <= v_u;
                z_b   <= s_m8(6 downto 0) & '0';
                z_acc <= resize(v_u, 22);
                z_cnt <= to_unsigned(7, 4);
                z_ins <= v_i;
                z_far <= v_f;
            elsif z_cnt /= 0 then
                z_acc <= v_sum;
                z_b   <= z_b(6 downto 0) & '0';
                z_cnt <= z_cnt - 1;
            end if;
            if s_ftrig = '1' then
                s_rc <= (others => '0');
            end if;
        end if;
    end process;

    p_res : process(clk)
    begin
        if rising_edge(clk) then
            if s_res_we = '1' then
                r_res(to_integer(s_res_wa)) <= s_res_wd;
            end if;
            s_res_q <= r_res(to_integer(s_res_ra));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Read-out: the phase between the four cells round each pixel. A counter
    -- that starts 22 clocks after the line start walks the two result rows a
    -- cell every four clocks; down the screen the two rows are mixed by the
    -- line's place between them, across by a running sum.
    ---------------------------------------------------------------------------
    p_disp : process(clk)
        variable v_dl : signed(11 downto 0);
        variable v_m  : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            if s_lt = '1' then
                v_dl := signed(resize(s_ln, 12)) - 15;
                if v_dl(11) = '1' then
                    d_ra <= (others => '0');
                    d_ky <= "00";
                else
                    d_ra <= unsigned(v_dl(10 downto 2));
                    d_ky <= unsigned(v_dl(1 downto 0));
                end if;
                if s_ln < 11 then d_blk <= '1'; else d_blk <= '0'; end if;
                d_wait <= to_unsigned(C_DW, 5);
                d_arm  <= '1';
            elsif d_arm = '1' then
                if d_wait = 0 then
                    d_arm <= '0';
                    dxe   <= (others => '0');
                else
                    d_wait <= d_wait - 1;
                end if;
            elsif dxe /= 2047 then
                dxe <= dxe + 1;
            end if;

            -- the cell the rows are read at: one behind the counter's, held at both ends of the row
            if d_arm = '1' and d_wait = 0 then
                d_c <= (others => '0');
            elsif dxe(1 downto 0) = "00" and dxe(10 downto 3) /= 0 and d_c /= s_ncm1 then
                d_c <= d_c + 1;
            end if;
            case dxe(1 downto 0) is
                when "10" =>
                    d_vf     <= signed(d_b(10 downto 0)) - signed(d_t(10 downto 0));
                when "11" =>
                    -- top row x 4, plus the line's share of (bottom - top), in two sums
                    if d_ky(1) = '1' then
                        v_m := shift_left(resize(d_vf, 13), 1);
                    else
                        v_m := (others => '0');
                    end if;
                    d_rp <= unsigned(signed(shift_left(resize(unsigned(d_t(10 downto 0)), 13), 2)) + v_m);
                when "00" =>
                    d_t  <= s_res_q;
                    if d_ky(0) = '1' then
                        v_m := resize(d_vf, 13);
                    else
                        v_m := (others => '0');
                    end if;
                    d_r  <= unsigned(signed(d_rp) + v_m);
                    d_l  <= d_r;
                    i_rt <= d_t(11);
                    if d_ky = "00" then i_rb <= d_t(11); else i_rb <= d_b(11); end if;
                    i_lt <= i_rt;
                    i_lb <= i_rb;
                when others =>
                    d_b   <= s_res_q;
                    d_dh  <= signed(d_r) - signed(d_l);
                    d_mix <= (i_rt xor i_lt) or (i_rb xor i_lt) or (i_lb xor i_lt);
                    d_sc  <= i_lt;
            end case;
            if dxe = 13 then
                d_o <= d_l & "00";
            else
                d_o <= d_o + unsigned(resize(d_dh, 15));
            end if;
            d_mix2 <= d_mix;
            d_sc2  <= d_sc;
        end if;
    end process;

    -- the upper row in the cell's last clock, the lower row in the next cell's first
    s_res_ra <= (d_ra(0) xor (not dxe(0))) & d_c;

    ---------------------------------------------------------------------------
    -- Bend: the smoothed tone above the field's darkest, times the Video
    -- gain, at every fourth column (16 pixels), joined by a running sum that
    -- stops at the line's last sample.
    ---------------------------------------------------------------------------
    p_bend : process(clk)
        variable v_m : signed(10 downto 0);
        variable v_b : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            b_ld <= '0';
            if u_d = '1' and vs_col(1 downto 0) = "00" then
                v_m := signed('0' & vs_new(15 downto 6)) - signed('0' & r_lo(12 downto 3));
                if v_m(10) = '1' then
                    b_m <= (others => '0');
                else
                    b_m <= unsigned(v_m(9 downto 0));
                end if;
                b_gs  <= s_bg;
                b_acc <= (others => '0');
                b_cnt <= to_unsigned(12, 4);
                if vs_col = 0 then b_first <= '1'; else b_first <= '0'; end if;
            elsif b_cnt /= 0 then
                if b_gs(11) = '1' then
                    b_acc <= shift_left(b_acc, 1) + resize(b_m, 22);
                else
                    b_acc <= shift_left(b_acc, 1);
                end if;
                b_gs  <= b_gs(10 downto 0) & '0';
                b_cnt <= b_cnt - 1;
                if b_cnt = 1 then
                    b_ld <= '1';
                end if;
            end if;

            if b_acc(21 downto 17) /= "00000" then
                v_b := (others => '1');
            else
                v_b := b_acc(16 downto 8);
            end if;
            if b_ld = '1' then
                if b_first = '1' then
                    b_d <= (others => '0');
                else
                    b_d <= signed('0' & v_b) - signed('0' & b_prev);
                end if;
                b_prev <= v_b;
                b_n    <= (others => '0');
            elsif b_n = 15 then
                b_d <= (others => '0');                        -- sixteen steps and no new sample: hold
            else
                b_n <= b_n + 1;
            end if;
            if b_ld = '1' and b_first = '1' then
                b_dda <= v_b & "0000";
            else
                b_dda <= b_dda + unsigned(resize(b_d, 13));
            end if;

            s_bf <= resize(b_dda, 15) - s_flow(17 downto 3);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Drawing: the band coordinate (phase, bent by the tone, moved by Flow),
    -- its colour from the palette memory, its place in the band for lines,
    -- keylines and round shading.
    ---------------------------------------------------------------------------
    p_pal : process(clk)
    begin
        if rising_edge(clk) then
            p_q <= C_PAL(to_integer(p_ra));
        end if;
    end process;

    p_draw : process(clk)
        variable v_side, v_neg, v_inv : std_logic;
        variable v_x   : unsigned(14 downto 0);
        variable v_s16 : unsigned(15 downto 0);
        variable v_f   : unsigned(6 downto 0);
        variable v_sh  : std_logic_vector(6 downto 0);
        variable v_k   : std_logic_vector(6 downto 0);
        variable v_y   : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            -- stage 39: which side of the outline, the band coordinate
            if d_mix2 = '1' then v_side := d_o(14); else v_side := d_sc2; end if;
            v_neg := s_fedge and v_side;
            v_x   := d_o xor (14 downto 0 => v_neg);
            v_s16 := (v_x & '1') + (s_bf & v_neg);
            w_c    <= v_s16(15 downto 1);
            w_side <= v_side;

            -- stage 40: the band's colour is asked for; how far into the band
            v_inv := s_fedge and w_side and s_two;
            p_ra  <= s_look & w_side & (w_c(14 downto 11) xor (3 downto 0 => v_inv));
            v_f   := w_c(10 downto 4);
            if v_f(6) = '1' then w_near <= not v_f(5 downto 0); else w_near <= v_f(5 downto 0); end if;

            -- stage 41: the distance to the band's edge, in half pixels
            w_e     <= w_near * s_wl7;
            w_near2 <= w_near;

            -- stage 42
            w_py <= unsigned(p_q(15 downto 10));
            w_pu <= signed(p_q(9 downto 5));
            w_pv <= signed(p_q(4 downto 0));
            if s_round = '1' then
                w_idx <= w_near2(5 downto 2);
            elsif w_e(12 downto 10) /= "000" then
                w_idx <= (others => '1');
            else
                w_idx <= w_e(9 downto 6);
            end if;

            -- stage 43: shading
            v_k   := s_round & s_lines & s_key & std_logic_vector(w_idx);
            v_sh  := f_shade(v_k);
            w_g   <= unsigned(v_sh(6 downto 3));
            w_a   <= unsigned(v_sh(2 downto 0));
            w_py2 <= w_py;
            w_pu2 <= w_pu;
            w_pv2 <= w_pv;

            -- stage 44: gain
            w_yg <= w_py2 * w_g;
            w_ug <= w_pu2 * signed('0' & w_g);
            w_vg <= w_pv2 * signed('0' & w_g);
            w_a2 <= w_a;

            -- stage 45: the pixel; black above the first finished row, neutral outside the picture
            v_y := resize(w_yg(8 downto 0), 11) + resize(w_yg(8 downto 2), 11) + resize(w_a2 & w_yg(8 downto 3), 11);
            if s_gv45 = '1' and d_blk = '0' then
                if v_y(10) = '1' or v_y(9 downto 8) = "11" then
                    s_qy <= to_unsigned(768, 10);
                else
                    s_qy <= v_y(9 downto 0);
                end if;
                s_qb <= (not w_ug(7)) & unsigned(w_ug(6 downto 0)) & "00";
                s_qr <= (not w_vg(7)) & unsigned(w_vg(6 downto 0)) & "00";
            else
                s_qy <= to_unsigned(64, 10);
                s_qb <= to_unsigned(512, 10);
                s_qr <= to_unsigned(512, 10);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Controls, once a field in the blanking: Level and Rings held against jitter, the
    -- tone range eased, the thresholds, the Video gain, the ring spacing, the
    -- flow, the oscillator's drift. One small sum a step.
    ---------------------------------------------------------------------------
    p_seq : process(clk)
        variable v_r   : unsigned(9 downto 0);
        variable v_kd   : signed(10 downto 0);
        variable v_ea, v_eb, v_na, v_nb : signed(13 downto 0);
        variable v_sp  : signed(10 downto 0);
        variable v_f11 : unsigned(10 downto 0);
        variable v_x11 : unsigned(10 downto 0);
        variable v_dv, v_dw : unsigned(10 downto 0);
        variable v_rt  : signed(9 downto 0);
        variable v_t   : unsigned(6 downto 0);
        variable v_g4  : unsigned(3 downto 0);
    begin
        if rising_edge(clk) then
            s_mclr <= '0';
            if s_fld = '1' then
                s_fok <= '1';
            end if;
            if s_vb = '1' then
                s_vq <= to_unsigned(1, 6);
            elsif s_vq = 41 then
                s_vq <= (others => '0');
            elsif s_vq /= 0 then
                s_vq <= s_vq + 1;
            end if;

            v_dv := dq_r & dq_n(16);
            v_dw := v_dv - resize(s_span, 11);

            case to_integer(s_vq) is
                when 1 =>
                    -- knobs follow once four counts away, or at either end of their travel
                    v_r := unsigned(registers_in(0));
                    v_kd := signed('0' & v_r) - signed('0' & h_lev);
                    if s_kv = '0' or v_r = 0 or v_r = 1023
                       or (v_kd(10 downto 2) /= "000000000" and v_kd(10 downto 2) /= "111111111") then
                        h_lev <= v_r;
                    end if;
                    v_r := unsigned(registers_in(7));
                    v_kd := signed('0' & v_r) - signed('0' & h_ring);
                    if s_kv = '0' or v_r = 0 or v_r = 1023
                       or (v_kd(10 downto 2) /= "000000000" and v_kd(10 downto 2) /= "111111111") then
                        h_ring <= v_r;
                    end if;
                    -- stepped knobs: a value below the number of steps is a label index (as written at
                    -- program load); otherwise the zone, taken once 8 counts inside it or at the top end
                    v_r := unsigned(registers_in(1));
                    if v_r(9 downto 3) = "0000000" then
                        s_look <= v_r(2 downto 0);
                    elsif (v_r(6 downto 3) /= "0000" and v_r(6 downto 3) /= "1111") or v_r(9 downto 3) = "1111111" then
                        s_look <= v_r(9 downto 7);
                    end if;
                    v_r := unsigned(registers_in(2));
                    if v_r(9 downto 2) = "00000000" then
                        s_kz <= std_logic_vector(v_r(1 downto 0));
                    elsif (v_r(7 downto 3) /= "00000" and v_r(7 downto 3) /= "11111") or v_r(9 downto 3) = "1111111" then
                        s_kz <= std_logic_vector(v_r(9 downto 8));
                    end if;
                    v_r := unsigned(registers_in(3));
                    if v_r(9 downto 3) = "0000000" then
                        s_grow <= v_r(2 downto 0);
                    elsif (v_r(6 downto 3) /= "0000" and v_r(6 downto 3) /= "1111") or v_r(9 downto 3) = "1111111" then
                        s_grow <= v_r(9 downto 7);
                    end if;
                    s_three <= registers_in(6)(0);
                    s_lines <= registers_in(6)(1);
                    s_round <= registers_in(6)(2);
                    s_fedge <= registers_in(6)(3);
                    s_osc   <= registers_in(6)(4);
                    s_kv    <= '1';
                when 2 =>
                    -- the tone range: the field's darkest and brightest smoothed values, eased by an eighth
                    if s_fok = '1' and r_max >= r_min then
                        if s_rv = '0' then
                            r_lo <= r_min & "000";
                            r_hi <= r_max & "000";
                            s_rv <= '1';
                        else
                            v_ea := signed(shift_left(resize(r_min, 14), 3)) - signed('0' & r_lo);
                            v_na := signed('0' & r_lo) + shift_right(v_ea, 3);
                            r_lo <= unsigned(v_na(12 downto 0));
                            v_eb := signed(shift_left(resize(r_max, 14), 3)) - signed('0' & r_hi);
                            v_nb := signed('0' & r_hi) + shift_right(v_eb, 3);
                            r_hi <= unsigned(v_nb(12 downto 0));
                        end if;
                    end if;
                    s_fok  <= '0';
                    s_mclr <= '1';
                when 3 =>
                    v_sp := signed('0' & r_hi(12 downto 3)) - signed('0' & r_lo(12 downto 3));
                    if v_sp < 32 then
                        s_span <= to_unsigned(32, 10);
                    else
                        s_span <= unsigned(v_sp(9 downto 0));
                    end if;
                    -- Level: 6 % .. 94 % of the range
                    v_f11 := resize(h_lev, 11) - resize(h_lev(9 downto 3), 11) + 64;
                    s_f10 <= v_f11(9 downto 0);
                when 4 =>
                    if s_three = '1' then
                        s_f10 <= s_f10 - resize(s_f10(9 downto 2), 10);
                    end if;
                when 5 =>
                    mp_acc <= (others => '0');
                    mp_b   <= s_f10;
                when 6 to 15 =>
                    if mp_b(9) = '1' then
                        mp_acc <= shift_left(mp_acc, 1) + resize(s_span, 20);
                    else
                        mp_acc <= shift_left(mp_acc, 1);
                    end if;
                    mp_b <= mp_b(8 downto 0) & '0';
                when 16 =>
                    v_x11 := resize(r_lo(12 downto 3), 11) + resize(mp_acc(19 downto 10), 11);
                    if v_x11(10) = '1' then
                        s_th1 <= (others => '1');
                    else
                        s_th1 <= v_x11(9 downto 0);
                    end if;
                when 17 =>
                    if r_hi(12 downto 3) > s_th1 then
                        s_rr <= r_hi(12 downto 3) - s_th1;
                    else
                        s_rr <= (others => '0');
                    end if;
                when 18 =>
                    s_rr <= s_rr - resize(s_rr(9 downto 3), 10);          -- 7/8 of the way to the brightest
                when 19 =>
                    if s_three = '1' then
                        s_th2 <= s_th1 + resize(s_rr(9 downto 1), 10);
                        s_th3 <= s_th1 + s_rr;
                    else
                        s_th2 <= (others => '1');
                        s_th3 <= (others => '1');
                    end if;
                    -- Video gain = knob x 80 / range (2.5 bands over the whole range at full)
                    v_r  := unsigned(registers_in(5));
                    dq_n <= resize(v_r & "000000", 17) + resize(v_r & "0000", 17);
                    dq_r <= (others => '0');
                when 20 to 36 =>
                    if v_dw(10) = '0' then
                        dq_r <= v_dw(9 downto 0);
                        dq_n <= dq_n(15 downto 0) & '1';
                    else
                        dq_r <= v_dv(9 downto 0);
                        dq_n <= dq_n(15 downto 0) & '0';
                    end if;
                when 37 =>
                    s_bg <= dq_n(11 downto 0);
                when 38 =>
                    -- Rings: a log scale, three steps a count; one band is 128 px / 2^(e / 1024)
                    s_e13 <= resize(h_ring & '0', 13) + resize(h_ring, 13) + resize(s_eoff, 13);
                when 39 =>
                    s_oct <= s_e13(12 downto 10);
                    s_m8  <= '1' & s_e13(9 downto 3);
                    case s_e13(9 downto 7) is
                        when "000"  => v_t := to_unsigned(123, 7);
                        when "001"  => v_t := to_unsigned(113, 7);
                        when "010"  => v_t := to_unsigned(103, 7);
                        when "011"  => v_t := to_unsigned(95, 7);
                        when "100"  => v_t := to_unsigned(87, 7);
                        when "101"  => v_t := to_unsigned(80, 7);
                        when "110"  => v_t := to_unsigned(73, 7);
                        when others => v_t := to_unsigned(67, 7);
                    end case;
                    case s_e13(12 downto 10) is
                        when "000"  => s_wl7 <= v_t;
                        when "001"  => s_wl7 <= '0' & v_t(6 downto 1);
                        when "010"  => s_wl7 <= "00" & v_t(6 downto 2);
                        when "011"  => s_wl7 <= "000" & v_t(6 downto 3);
                        when others => s_wl7 <= "0000" & v_t(6 downto 4);
                    end case;
                when 40 =>
                    -- Flow: still in the middle of the knob, up to 4 phase steps a field either way
                    v_r := unsigned(registers_in(4));
                    if v_r(9 downto 5) /= "10000" and v_r(9 downto 5) /= "01111" then
                        v_rt   := signed((not v_r(9)) & v_r(8 downto 0));
                        s_flow <= s_flow + unsigned(resize(v_rt, 18));
                    end if;
                    -- Grow: the distance past which the rings widen, 512 px halving to 8 px
                    -- (SD: 256 px halving to 8 px, the top two steps alike: 8 px is two cells)
                    v_g4 := to_unsigned(11, 4) - resize(s_grow, 4);
                    if s_sd = '1' and s_grow /= 7 then
                        v_g4 := v_g4 - 1;
                    end if;
                    s_gk <= v_g4;
                    if s_grow = 0 then s_gon <= '0'; else s_gon <= '1'; end if;
                    s_two <= C_TWO(to_integer(s_look));
                    s_key <= C_KEY(to_integer(s_look));
                    o_pt  <= o_pt + 1;
                when others =>
                    null;
            end case;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The program's own active window: starts 3 or 4 clocks after the
    -- source's, whichever keeps its place against hsync at the usual parity;
    -- ends on its own pixel count.
    ---------------------------------------------------------------------------
    p_gav : process(clk)
    begin
        if rising_edge(clk) then
            g_hsq <= data_in.hsync_n;
            g_hsr <= g_hsq and not data_in.hsync_n;
            g_avq <= data_in.avid;
            g_avr <= data_in.avid and not g_avq;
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
            if g_pc = 15 then
                g_par <= '1';
            elsif g_pc = 0 then
                g_par <= '0';
            end if;
            if (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') then
                g_avid <= '1';
                g_cnt  <= (others => '0');
            elsif g_avid = '1' then
                g_cnt <= g_cnt + 1;
                if g_cnt = g_wm1 or g_hsr = '1' then
                    g_avid <= '0';
                end if;
            end if;
            if s_vb = '1' and s_wl /= 0 then
                g_wm1 <= s_wl - 1;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Output: syncs and the active window through a delay ring; [1 2 1] across
    -- on all three channels, neutral outside the window (those registers are
    -- the outputs).
    ---------------------------------------------------------------------------
    p_rg : process(clk)
    begin
        if rising_edge(clk) then
            r_rg(to_integer(s_wp)) <= "000000000000" & g_avid & s1_fn & s1_vs & s1_hs;
            s_rgq <= r_rg(to_integer(s_wp - C_RING));
        end if;
    end process;

    p_out : process(clk)
    begin
        if rising_edge(clk) then
            s_wp   <= s_wp + 1;
            s_gv45 <= s_rgq(3);
            s_gv46 <= s_gv45;
            s_gv47 <= s_gv46;
            s_syd(1) <= s_rgq(2 downto 0);
            for i in 2 to 6 loop
                s_syd(i) <= s_syd(i - 1);
            end loop;

            s_qy1 <= s_qy; s_qy2 <= s_qy1;
            s_qb1 <= s_qb; s_qb2 <= s_qb1;
            s_qr1 <= s_qr; s_qr2 <= s_qr1;
            if s_gv47 = '1' then
                s_fy <= resize(shift_right(resize(s_qy2, 12) + resize(s_qy1 & '0', 12) + resize(s_qy, 12) + 2, 2), 10);
                s_fb <= resize(shift_right(resize(s_qb2, 12) + resize(s_qb1 & '0', 12) + resize(s_qb, 12) + 2, 2), 10);
                s_fr <= resize(shift_right(resize(s_qr2, 12) + resize(s_qr1 & '0', 12) + resize(s_qr, 12) + 2, 2), 10);
            else
                s_fy <= to_unsigned(64, 10);
                s_fb <= to_unsigned(512, 10);
                s_fr <= to_unsigned(512, 10);
            end if;
            s_oav <= s_gv47;
            s_osy <= s_syd(6);
        end if;
    end process;

    data_out.y       <= std_logic_vector(s_fy);
    data_out.u       <= std_logic_vector(s_fr);                -- the hardware's U is Cr
    data_out.v       <= std_logic_vector(s_fb);
    data_out.avid    <= s_oav;
    data_out.hsync_n <= s_osy(0);
    data_out.vsync_n <= s_osy(1);
    data_out.field_n <= s_osy(2);

end architecture;
