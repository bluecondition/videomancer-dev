-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- 2026-11-15: K6 camera top +25 % (Ron)
--
-- Streak v0.6.0 (phase-2 diag) -- Heirloom #7, rebuilt from the photo WIN_20230129_00_40_34.
--
-- The photo: the upper two thirds are horizontally smeared noise through a
-- three-channel colourizer (green / blue folds of the source, red set per
-- band), cut by hard horizontal seams; the bands get thinner down the frame
-- (78 lines at the top, 32 at the bottom: a band clock swept by the vertical
-- ramp); every eighth band is a clean blue/green strip.  Below a diagonal
-- (x = 1.74 y - 90) the picture is frozen into a mosaic: each band holds one
-- line, sampled-and-held into 41-px blocks with slewed edges, on full blue
-- (magenta / cyan / white / blue blocks).  The same diagonal ramp lights a
-- green ridge along the edge, fringes the edge with fold stripes, and darkens
-- green and blue toward the top-right corner, which stays red.
--
-- The patch (see SUMMARY.md):
--   source: smeared noise (xorshift16 white noise seeded per line by a hash ->
--           2-pole x IIR -> 1-pole y IIR through a line RAM, restarted at every
--           band seam) + Osc blobs (a slower 2-pole/1-pole octave) or camera luma
--   band clock: phase(line) by a 2nd-order DDA (phi += F; F += K), rolling
--   8-step sequencer per band: red level; step 0 = a clean held strip
--   diagonal ramp d = x - edge(y): wipe key (mosaic), ridge, edge stripes,
--           blue bias, green VCA; each band can tear sideways on its own LFO
--   mosaic: S&H at the block clock (phase per band) + slew, line hold per band
--           with slow drift (hold RAM)
--   colourizer: G = fold(theta), B = 1 - fold + bias, R = the red sequence read
--           at (band + x slant, +-1.5 steps across the frame) + blob noise / 2
--
--   K1  Bands    band density, 4 .. 64 per frame (23.9 = the photo)
--   K2  Taper    bipolar: bands thicken down the frame 9.7:1 .. equal (50 %) ..
--                the photo's 2.4:1 thinning (76 %) .. 9.5:1
--   K3  Blocks   mosaic block width 7 .. 41 (photo, 59 %) .. 478 px
--   K4  Speed    bipolar: the bands roll and the noise rides with them; still at the centre
--   K5  Palette  10 steps: Photo / Plaid (the red sequence also steps across x: a red
--                tartan) / the eight shared Heirloom palettes (C_KPAL)
--   K6  Camera   camera strength (K6 camera pass): a gain on the camera luma above black,
--                ahead of the colourizer and red terms: 0 = no camera (a black input's
--                picture), 25 % = the shipped x1, 50 % = x2, 100 % = x2.9; the Osc blobs
--                x0 / 0.5 / 1 / 2.  (K6 Hue, the colourizer phase, is dropped: fixed at the
--                photo's centre.)
--   S7  Mosaic   Below (the photo) / Above: the wipe key inverted
--   S8  Edge     where the diagonal sits: Corner (the photo, the old K5 Edge at 267) /
--                Half (the old K5 at 420: the mosaic takes about half the frame)
--   S9  Flip     mosaic on the right, the diagonal mirrored
--   S10 Smear    Short / Long streaks
--   S11 Source   Video / Osc
--   P12 STREAK   noise depth: 0 = clean colour bands .. storm; above the photo's
--                43 % every band also tears sideways on its own LFO (to +-396 px)
--
-- Generated avid; output conditioning (luma [1 2 1], chroma 9-tap, luma 13/16)
-- before the blanking gate.  Latency 46 clocks in every mode (+ 2 IO-align pad
-- stages = 48).  25 EBR: noise and hold line RAMs (1024 x 16, half resolution), a
-- 256 x 32 delay ring, three 256 x 16 delay rings, three RGB->YUV contribution ROMs,
-- the red-sequence ROM, the sync delay ring, the chroma 8-delay ring and the K5
-- palette table.
-- Colours in the hardware convention (u = Cr, v = Cb).

-- K6 camera pass 2026-11-15: K6 = Camera (camera strength, new); K6 Hue dropped (fixed at 512, the photo).
-- 2026-12-15 v0.7.0, uniform Heirloom controls: S8 Red Bands / Plaid -> K5 Palette steps 0 / 1 (+ eight shared
-- steps that recolour the finished picture, 4 clocks, latency 42 -> 46, 44 -> 48 with the pad); K5 Edge -> S8
-- Edge Corner / Half (the old law at 267 / 420, instant; the K5 glide channel is gone).
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture streak of program_top is
    -- IO-align pad: 2 register stages after the program's own output so the
    -- data_in -> data_out latency (46 + 2 = 48 clocks) is a multiple of 4,
    -- as the SDK requires; must match processing_delay_clks in the TOML.
    constant C_PROCESSING_DELAY_CLKS : natural := 48;
    signal s_io_align_in : t_video_stream_yuv444_30b;
    type t_io_align_pad is array (0 to 1) of t_video_stream_yuv444_30b;
    signal s_io_align_pad : t_io_align_pad;
    constant C_LAT : integer := 46;   -- the program's own latency (+ the 2-stage pad = processing_delay_clks)

    constant C_SALT1 : unsigned(15 downto 0) := x"01DE";   -- 0x1D3 + 11
    constant C_SALT2 : unsigned(15 downto 0) := x"7A9C";   -- 0x7A91 + 11
    constant C_PHI0  : unsigned(31 downto 0) := x"FF9A1CF3";     -- -0.398 band, Q24

    ---------------------------------------------------------------------------
    -- per-timing-ID constants
    ---------------------------------------------------------------------------
    function f_ys(t : std_logic_vector(3 downto 0)) return unsigned is   -- virtual lines per line, Q8
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(1138, 11);
            when 4          => return to_unsigned(576, 11);
            when 8          => return to_unsigned(960, 11);
            when 12         => return to_unsigned(480, 11);
            when 5 | 6 | 14 => return to_unsigned(384, 11);
            when 1 | 2 | 10 => return to_unsigned(512, 11);
            when others     => return to_unsigned(256, 11);
        end case;
    end function;
    function f_s2(t : std_logic_vector(3 downto 0)) return unsigned is   -- ys^2, Q16
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(1295044, 21);
            when 4          => return to_unsigned(331776, 21);
            when 8          => return to_unsigned(921600, 21);
            when 12         => return to_unsigned(230400, 21);
            when 5 | 6 | 14 => return to_unsigned(147456, 21);
            when 1 | 2 | 10 => return to_unsigned(262144, 21);
            when others     => return to_unsigned(65536, 21);
        end case;
    end function;
    function f_kx(t : std_logic_vector(3 downto 0)) return unsigned is   -- virtual px per px, Q8
    begin
        case to_integer(unsigned(t)) is
            when 0 | 4 | 8 | 12 => return to_unsigned(683, 10);
            when 5 | 6 | 14     => return to_unsigned(384, 10);
            when others         => return to_unsigned(256, 10);
        end case;
    end function;
    function f_xc(t : std_logic_vector(3 downto 0)) return unsigned is   -- x pole class
    begin
        case to_integer(unsigned(t)) is
            when 0 | 4 | 8 | 12 => return to_unsigned(2, 2);
            when 5 | 6 | 14     => return to_unsigned(1, 2);
            when others         => return to_unsigned(0, 2);
        end case;
    end function;
    function f_vc(t : std_logic_vector(3 downto 0)) return unsigned is   -- y pole class
    begin
        case to_integer(unsigned(t)) is
            when 0 | 8                        => return to_unsigned(2, 2);
            when 1 | 2 | 4 | 5 | 6 | 10 | 12 | 14 => return to_unsigned(1, 2);
            when others                       => return to_unsigned(0, 2);
        end case;
    end function;

    -- the pixel / line hash, one round per function (adds give the carries)
    function rotl(a : unsigned(15 downto 0); k : integer) return unsigned is
    begin
        return a(15 - k downto 0) & a(15 downto 16 - k);
    end function;
    function hr2(a : unsigned(15 downto 0)) return unsigned is
    begin
        return a xor rotl(a, 5) xor rotl(a, 11);
    end function;
    function hr3(a : unsigned(15 downto 0)) return unsigned is
    begin
        return a + (a(12 downto 0) & "000") + x"6A09";
    end function;
    function hr4(a : unsigned(15 downto 0)) return unsigned is
    begin
        return a xor rotl(a, 7);
    end function;
    function hr5(a : unsigned(15 downto 0)) return unsigned is
    begin
        return a + (a(10 downto 0) & "00000") + (a(14 downto 0) & '0');
    end function;
    function hr6(a : unsigned(15 downto 0)) return unsigned is
    begin
        return a xor (x"00" & a(15 downto 8));
    end function;


    -- saturate a signed value to a signed width
    function sats(v : signed; w : integer) return signed is
        variable r : signed(w - 1 downto 0);
        variable ok : std_logic;
    begin
        ok := '1';
        for i in w - 1 to v'length - 2 loop
            if v(i) /= v(v'length - 1) then ok := '0'; end if;
        end loop;
        if ok = '1' then
            r := v(w - 1 downto 0);
        else
            r := (others => not v(v'length - 1));
            r(w - 1) := v(v'length - 1);
        end if;
        return r;
    end function;

    -- RGB -> YUV contribution ROMs: {Y 11, U 10, V 10} per 8-bit channel value (each term / 32)
    type t_rom is array (0 to 255) of std_logic_vector(31 downto 0);
    function f_rom(ky, ku, kv : integer) return t_rom is
        variable t : t_rom;
    begin
        for i in 0 to 255 loop
            t(i) := '0' & std_logic_vector(to_unsigned((i * ky) / 32, 11)) & std_logic_vector(to_unsigned((i * ku) / 32, 10))
                    & std_logic_vector(to_unsigned((i * kv) / 32, 10));
        end loop;
        return t;
    end function;
    constant C_ROM_R : t_rom := f_rom(81, 112, 38);
    constant C_ROM_G : t_rom := f_rom(159, 94, 74);
    constant C_ROM_B : t_rom := f_rom(31, 18, 112);

    -- the 8-step red sequence with 32 interpolated sub-steps per step (read at band + x slant)
    type t_rom8 is array (0 to 255) of std_logic_vector(7 downto 0);
    function f_rseq return t_rom8 is
        type t_seq is array (0 to 8) of integer;
        constant sq : t_seq := (30, 93, 166, 221, 213, 171, 117, 92, 30);
        variable t : t_rom8;
    begin
        for i in 0 to 255 loop
            t(i) := std_logic_vector(to_unsigned((32 * sq(i / 32) + (sq(i / 32 + 1) - sq(i / 32)) * (i mod 32)) / 32, 8));
        end loop;
        return t;
    end function;
    constant C_RSEQ : t_rom8 := f_rseq;

    -- K5 Palette shared steps: kpal_vhdl(post13 = True) of .heirloom_work/uniformity/palette/kpal_snippet.py,
    -- pasted as generated (streak has no build hook); the same table as yolk's and spearhead's.
    -- K5 Palette steps 3..10 (Vega, Ultra, Moss, Mint, Terra, Ember, Ocean, Gold): slot (step mod 8) & warm & band -> Y/16, U/32, V/32
    type t_kpal is array (0 to 511) of std_logic_vector(15 downto 0);
    constant C_KPAL : t_kpal := (
        x"1DF5", x"25F5", x"29D5", x"31B5", x"35B5", x"3D95", x"4195", x"4975", x"4D75", x"5555", x"5935", x"6135",
        x"6515", x"6D15", x"7515", x"7D15", x"8534", x"8D54", x"9553", x"9D73", x"A592", x"AD92", x"B5B1", x"BDD1",
        x"C5D0", x"CDF0", x"D60F", x"DE0F", x"DE0F", x"DE0F", x"DE0F", x"DE0F", x"1DF5", x"29F5", x"35F5", x"41D4",
        x"4DD4", x"59D4", x"65D4", x"71B4", x"7DB3", x"89B3", x"9593", x"A193", x"AD93", x"B992", x"C192", x"C192",
        x"C592", x"C5B1", x"C9B1", x"CDB1", x"CDD1", x"D1D0", x"D1F0", x"D5F0", x"D9F0", x"DA0F", x"DE0F", x"DE0F",
        x"DE0F", x"DE0F", x"DE0F", x"DE0F", x"1A10", x"1E10", x"260F", x"2A2F", x"2E2E", x"362E", x"3A2E", x"3E2D",
        x"422D", x"4A4C", x"4E4C", x"524B", x"5A4B", x"5E4B", x"664A", x"6E4B", x"764B", x"7E4B", x"864B", x"924B",
        x"9A4C", x"A24C", x"AA4C", x"B24C", x"BE4C", x"C62C", x"CE2D", x"D62D", x"D62D", x"D62D", x"D62D", x"D62D",
        x"1A10", x"1E10", x"260F", x"2A2F", x"2E2E", x"362E", x"3A2E", x"3E2D", x"422D", x"4A4C", x"4E4C", x"524B",
        x"5A4B", x"5E4B", x"626A", x"666A", x"6A6A", x"6E6A", x"7269", x"7A69", x"7E69", x"8269", x"8669", x"8A88",
        x"8E88", x"9288", x"9688", x"9A88", x"9A88", x"9A88", x"9A88", x"9A88", x"2DD4", x"31D4", x"39B4", x"41B4",
        x"4994", x"4D94", x"5575", x"5D75", x"6555", x"6955", x"7135", x"7915", x"8115", x"84F6", x"8D15", x"9114",
        x"9532", x"9951", x"9D70", x"A18F", x"A5AD", x"A9CC", x"A9EB", x"AE09", x"B228", x"B647", x"BA45", x"BE64",
        x"BE64", x"BE64", x"BE64", x"BE64", x"2DD4", x"31F4", x"3614", x"3A33", x"3E53", x"4253", x"4673", x"4A93",
        x"4EB3", x"52D3", x"56D3", x"5AF3", x"5F13", x"6733", x"6B32", x"7331", x"7710", x"7F0F", x"82EE", x"8AED",
        x"92CC", x"96CB", x"9EC9", x"A6A8", x"AAA7", x"B286", x"BA85", x"BE64", x"BE64", x"BE64", x"BE64", x"BE64",
        x"1A11", x"2611", x"2DF1", x"39D1", x"45B1", x"51B1", x"5991", x"6571", x"7151", x"7D51", x"8531", x"9111",
        x"9D11", x"A8F1", x"ACF1", x"AD11", x"B131", x"B151", x"B152", x"B172", x"B192", x"B5B2", x"B5D3", x"B5F3",
        x"B613", x"BA13", x"BA33", x"BA54", x"BA54", x"BA54", x"BA54", x"BA54", x"1A11", x"1E32", x"2232", x"2633",
        x"2E33", x"3233", x"3654", x"3A54", x"4255", x"4655", x"4A55", x"4E76", x"5276", x"5A76", x"5E76", x"6256",
        x"6A35", x"7215", x"75F5", x"7DD4", x"81B4", x"8993", x"8D73", x"9552", x"9932", x"A112", x"A8F1", x"ACD1",
        x"ACD1", x"ACD1", x"ACD1", x"ACD1", x"2DF0", x"35F0", x"3DEF", x"45CF", x"4DCF", x"55CF", x"59CF", x"61CE",
        x"69CE", x"71CE", x"79CE", x"81CE", x"89CD", x"91CD", x"95CD", x"95EC", x"960C", x"960B", x"962B", x"962A",
        x"964A", x"9669", x"9669", x"9688", x"96A8", x"96A7", x"96C7", x"9AE6", x"9AE6", x"9AE6", x"9AE6", x"9AE6",
        x"2DF0", x"35EF", x"3E0E", x"460E", x"4E2D", x"564C", x"5E4C", x"666B", x"6E6A", x"768A", x"7EA9", x"86A8",
        x"8EC7", x"96C7", x"9AC7", x"9EC7", x"A2A7", x"AAA8", x"AE88", x"B289", x"B689", x"BA69", x"BE6A", x"C24A",
        x"CA4B", x"CE2B", x"D22C", x"D60C", x"D60C", x"D60C", x"D60C", x"D60C", x"3DD2", x"41D2", x"49B2", x"4DB2",
        x"5592", x"5D92", x"6172", x"6972", x"6D72", x"7552", x"7D52", x"8132", x"8932", x"8D12", x"9512", x"9932",
        x"A132", x"A551", x"AD71", x"B171", x"B991", x"BDB1", x"C5B0", x"C9D0", x"D1D0", x"D5F0", x"DE10", x"E20F",
        x"E20F", x"E20F", x"E20F", x"E20F", x"3DD2", x"41F2", x"4A12", x"5231", x"5631", x"5E50", x"6270", x"6A70",
        x"728F", x"76AF", x"7ECF", x"82CE", x"8AEE", x"930D", x"970D", x"9EED", x"A2EE", x"AACE", x"AECE", x"B6AE",
        x"BA8E", x"BE8E", x"C66F", x"CA6F", x"D24F", x"D62F", x"DE2F", x"E20F", x"E20F", x"E20F", x"E20F", x"E20F",
        x"2A2F", x"322F", x"360F", x"3E10", x"4210", x"4A10", x"4DF0", x"55F0", x"59F0", x"61D0", x"65D1", x"6DD1",
        x"71D1", x"79B1", x"7DB1", x"85D1", x"89D0", x"91F0", x"95F0", x"99EF", x"A20F", x"A60F", x"AE0E", x"B22E",
        x"B62E", x"BE4E", x"C24D", x"CA4D", x"CA4D", x"CA4D", x"CA4D", x"CA4D", x"2A2F", x"322F", x"364F", x"3E4F",
        x"426E", x"466E", x"4E6E", x"528E", x"568E", x"5EAD", x"62AD", x"6ACD", x"6ECD", x"72CD", x"76CD", x"76AD",
        x"76AD", x"768E", x"7A6E", x"7A6E", x"7A4F", x"7A2F", x"7A2F", x"7A10", x"79F0", x"79F0", x"79D1", x"7DB1",
        x"7DB1", x"7DB1", x"7DB1", x"7DB1", x"1E2F", x"222F", x"224F", x"264F", x"2A6F", x"2E6F", x"2E6E", x"328E",
        x"368E", x"3A8E", x"3AAE", x"3EAE", x"42CE", x"46CD", x"4ACD", x"52CD", x"5ACD", x"62CC", x"6ACC", x"72CB",
        x"7ACB", x"82CB", x"8ACA", x"92AA", x"9EAA", x"A6A9", x"AEA9", x"B6A9", x"B6A9", x"B6A9", x"B6A9", x"B6A9",
        x"1E2F", x"222F", x"224F", x"264F", x"2A6F", x"2E6F", x"2E6E", x"328E", x"368E", x"3A8E", x"3AAE", x"3EAE",
        x"42CE", x"46CD", x"46CD", x"4AED", x"4EED", x"52EC", x"570C", x"5B0C", x"5F0B", x"632B", x"672A", x"672A",
        x"6B4A", x"6F49", x"7349", x"7769", x"7769", x"7769", x"7769", x"7769"
    );

    function f_km(t : std_logic_vector(3 downto 0)) return unsigned is   -- noise gain per mode, Q6
    begin
        case to_integer(unsigned(t)) is
            when 0 | 8          => return to_unsigned(44, 7);
            when 4 | 12         => return to_unsigned(64, 7);
            when 5 | 6 | 14     => return to_unsigned(94, 7);
            when 1 | 2 | 10     => return to_unsigned(92, 7);
            when others         => return to_unsigned(125, 7);
        end case;
    end function;
    function f_gb(t : std_logic_vector(3 downto 0)) return unsigned is   -- blob noise gain: x4 x3 x2 x1.5 x1
    begin
        case to_integer(unsigned(t)) is
            when 0 | 8          => return to_unsigned(4, 3);
            when 4 | 12         => return to_unsigned(3, 3);
            when 5 | 6 | 14     => return to_unsigned(2, 3);
            when 1 | 2 | 10     => return to_unsigned(1, 3);
            when others         => return to_unsigned(0, 3);
        end case;
    end function;

    ---------------------------------------------------------------------------
    -- RAMs: noise line {vF 8, vB 8} and hold line {dev 10, r 5, keyed 1}
    ---------------------------------------------------------------------------
    type t_ram is array (0 to 1023) of std_logic_vector(15 downto 0);
    type t_ring is array (0 to 255) of std_logic_vector(31 downto 0);
    signal nram : t_ram := (others => (others => '0'));
    signal hram : t_ram := (others => (others => '0'));
    signal rram : t_ring := (others => (others => '0'));
    attribute no_rw_check : boolean;
    attribute no_rw_check of nram : signal is true;
    attribute no_rw_check of hram : signal is true;
    attribute no_rw_check of rram : signal is true;
    signal n_ra, n_wa, h_ra, h_wa, c21 : unsigned(10 downto 0) := (others => '0');
    signal r_wd, r_q : std_logic_vector(31 downto 0) := (others => '0');
    signal r_we : std_logic := '0';
    signal rom_r, rom_g, rom_b : std_logic_vector(31 downto 0) := (others => '0');
    signal rseq : std_logic_vector(7 downto 0) := (others => '0');
    -- sync delay ring (44 clocks) and the chroma 8-delay ring of the output conditioning
    type t_sring is array (0 to 255) of std_logic_vector(3 downto 0);
    signal sram : t_sring := (others => (others => '1'));
    type t_cring is array (0 to 255) of std_logic_vector(19 downto 0);
    signal cram : t_cring := (others => "10000000001000000000");
    attribute no_rw_check of sram : signal is true;
    attribute no_rw_check of cram : signal is true;
    signal s_wc : unsigned(7 downto 0) := (others => '0');
    signal s_in, s_q, s_out : std_logic_vector(3 downto 0) := (others => '1');
    signal c_q, c_old : std_logic_vector(19 downto 0) := "10000000001000000000";
    -- pure clock-delay rings in place of FF copy chains (write at s_wc, read k behind, + fabric register):
    -- edge ramp 12 -> 18 (k 4), red noise 16 -> 20 (k 2), virtual x 9 -> 27 (k 16)
    type t_dring is array (0 to 255) of std_logic_vector(15 downto 0);
    signal eram, qram, xram : t_dring := (others => (others => '0'));
    attribute no_rw_check of eram : signal is true;
    attribute no_rw_check of qram : signal is true;
    attribute no_rw_check of xram : signal is true;
    signal e_q, q_q, x_q : std_logic_vector(15 downto 0) := (others => '0');
    signal n_wd, h_wd : std_logic_vector(15 downto 0) := (others => '0');
    signal n_we, h_we : std_logic := '0';
    signal n_q, h_q : std_logic_vector(15 downto 0) := (others => '0');

    -- timing
    signal t_ys : unsigned(10 downto 0) := to_unsigned(256, 11);
    signal t_s2 : unsigned(20 downto 0) := to_unsigned(65536, 21);
    signal t_kx : unsigned(9 downto 0) := to_unsigned(256, 10);
    signal t_xc, t_vc : unsigned(1 downto 0) := (others => '0');
    signal t_ty : unsigned(11 downto 0) := to_unsigned(448, 12);
    signal t_km : unsigned(6 downto 0) := to_unsigned(125, 7);
    signal t_gb : unsigned(2 downto 0) := (others => '0');

    -- zone / width
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc : unsigned(9 downto 0) := (others => '0');
    signal s_avq : std_logic := '0';
    signal s_hcnt, s_wmax, s_w : unsigned(11 downto 0) := to_unsigned(1920, 12);

    -- glides: K1, K2, K3, (3: idle since v0.7.0, was K5 Edge), P12, K6 (Q.3)
    type t_g is array(0 to 5) of unsigned(12 downto 0);
    signal s_g : t_g := (to_unsigned(340 * 8, 13), to_unsigned(775 * 8, 13), to_unsigned(605 * 8, 13),
                         to_unsigned(293 * 8, 13), to_unsigned(445 * 8, 13), to_unsigned(512 * 8, 13));
    -- K6 Camera: camera gain (Q3, 8 = the shipped x1) and the Osc blob gain select, per field
    signal c_g5 : unsigned(4 downto 0) := to_unsigned(20, 5);       -- 0 .. 29
    signal c_osel : unsigned(1 downto 0) := to_unsigned(3, 2);
    signal gl_k, gl_o, gl_n : unsigned(12 downto 0) := (others => '0');
    signal gl_d : signed(13 downto 0) := (others => '0');
    signal gl_w : std_logic := '0';
    signal q_gon : std_logic := '0';
    signal q_gi : unsigned(2 downto 0) := (others => '0');
    signal q_gph : unsigned(1 downto 0) := (others => '0');

    -- serial multiplier (26 x 22), 15 slots of 32 clocks
    signal q_p : unsigned(4 downto 0) := (others => '0');
    signal q_ld, q_st : std_logic := '0';
    signal q_wr : std_logic_vector(1 to 12) := (others => '0');
    signal m_a  : unsigned(25 downto 0) := (others => '0');
    signal m_b  : unsigned(21 downto 0) := (others => '0');
    signal m_h  : unsigned(25 downto 0) := (others => '0');
    signal m_l  : unsigned(21 downto 0) := (others => '0');

    -- per-field values
    signal f_bq   : unsigned(14 downto 0) := to_unsigned(6125, 15);
    signal f_t10  : signed(10 downto 0) := to_signed(427, 11);      -- K2 taper, signed (negative = bands thicken down)
    signal f_b1   : unsigned(21 downto 0) := to_unsigned(216583, 22);
    signal f_b2   : unsigned(17 downto 0) := to_unsigned(36742, 18);
    signal f_f0   : unsigned(23 downto 0) := to_unsigned(216726, 24);
    signal f_kk   : unsigned(23 downto 0) := to_unsigned(287, 24);    -- DDA K, two's complement
    signal f_kneg : std_logic := '0';
    signal f_inc  : unsigned(13 downto 0) := to_unsigned(1598, 14);
    signal f_incp : unsigned(14 downto 0) := to_unsigned(1592, 15);
    signal f_cx   : signed(12 downto 0) := to_signed(810, 13);    -- S8 Edge: the wipe corner (Corner 810 / 579,
    signal f_cy   : signed(11 downto 0) := to_signed(579, 12);    -- Half 1124 / 391)
    signal f_ncy  : signed(11 downto 0) := to_signed(-579, 12);
    signal f_sl   : unsigned(2 downto 0) := to_unsigned(3, 3);
    signal f_phi0 : unsigned(31 downto 0) := C_PHI0;
    signal f_oy8 : unsigned(19 downto 0) := (others => '0');
    signal f_sp   : signed(10 downto 0) := (others => '0');
    signal f_base : signed(11 downto 0) := to_signed(220, 12);
    signal f_gp   : unsigned(10 downto 0) := to_unsigned(778, 11);
    signal f_gm   : unsigned(4 downto 0) := to_unsigned(24, 5);
    signal f_ge   : unsigned(2 downto 0) := to_unsigned(5, 3);
    signal f_above, f_plaid, f_flip, f_long, f_osc : std_logic := '0';
    -- K5 Palette (10 steps, 2026-12-15): 0 Photo, 1 Plaid (f_plaid), 2..9 the shared steps (s_kpon) through C_KPAL
    signal s_pali : unsigned(3 downto 0) := (others => '0');
    signal s_k5p  : unsigned(13 downto 0) := (others => '0');   -- K5 x 10: step = bits 13..10
    signal s_kpon : std_logic := '0';
    signal kp_a : unsigned(8 downto 0) := (others => '0');
    signal kp_q, kp_f : std_logic_vector(15 downto 0) := (others => '0');
    signal kp_y1, kp_y2, kp_y3, kp_yo : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal kp_u1, kp_u2, kp_u3, kp_uo : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal kp_v1, kp_v2, kp_v3, kp_vo : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal f_tt  : unsigned(11 downto 0) := (others => '0');   -- tear LFO clock (+8 per field)
    signal f_te  : unsigned(9 downto 0) := (others => '0');    -- P12 above the photo
    signal f_a8  : unsigned(7 downto 0) := (others => '0');    -- tear depth (0 at or below the photo)
    signal f_fx  : unsigned(2 downto 0) := to_unsigned(4, 3);   -- fine x pole shift 3..6
    signal f_fxr : unsigned(6 downto 0) := to_unsigned(8, 7);   -- its rounding constant
    signal f_bx  : unsigned(2 downto 0) := to_unsigned(7, 3);   -- big x pole shift 5..7
    signal f_bxr : unsigned(6 downto 0) := to_unsigned(64, 7);  -- its rounding constant
    signal f_fy0 : unsigned(2 downto 0) := to_unsigned(3, 3);   -- fine y pole shift 1..4
    signal f_fy0r : unsigned(3 downto 0) := to_unsigned(4, 4);
    signal f_by  : unsigned(2 downto 0) := to_unsigned(5, 3);   -- big y pole shift 3..5
    signal f_byr : unsigned(4 downto 0) := to_unsigned(16, 5);
    signal f_cs  : std_logic := '1';                            -- camera smear 1/8 (else 1/4)

    -- per-line engine (next line) and the committed line values
    signal le_st : unsigned(5 downto 0) := (others => '0');
    signal le_first : std_logic := '1';
    signal q_tgo : std_logic := '0';
    signal q_tsel : std_logic_vector(1 downto 0) := "00";
    signal ln_ph  : unsigned(31 downto 0) := C_PHI0;
    signal ln_f   : unsigned(23 downto 0) := (others => '0');
    signal ln_thr : signed(23 downto 0) := (others => '0');
    signal ln_yv  : unsigned(19 downto 0) := (others => '0');
    signal ln_line : unsigned(11 downto 0) := (others => '0');
    signal ln_np  : unsigned(7 downto 0) := (others => '0');
    signal hu     : unsigned(15 downto 0) := (others => '0');
    signal l_thr  : signed(13 downto 0) := (others => '0');
    signal l_kline, l_clean, l_bst : std_logic := '0';
    signal l_jit  : signed(7 downto 0) := (others => '0');
    signal l_off  : signed(10 downto 0) := (others => '0');
    signal l_step : unsigned(2 downto 0) := (others => '0');
    signal l_seed : unsigned(15 downto 0) := (others => '0');
    signal l_shp  : unsigned(7 downto 0) := (others => '0');
    -- band tear: per-band LFO phase, triangle, serial product with the depth
    signal le_tp  : unsigned(11 downto 0) := (others => '0');
    signal le_tr  : signed(9 downto 0) := (others => '0');
    signal le_acc : signed(18 downto 0) := (others => '0');
    signal le_b   : unsigned(7 downto 0) := (others => '0');

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_wm1 : unsigned(11 downto 0) := to_unsigned(1919, 12);
    signal g_start : std_logic := '0';

    -- camera (source time): smear, then the colourizer and red terms
    signal c_y : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal c_av, c_avq : std_logic := '0';
    signal c_sm : unsigned(13 downto 0) := to_unsigned(502 * 16, 14);
    signal c_dl : signed(10 downto 0) := (others => '0');
    signal c_dgp : signed(16 downto 0) := (others => '0');
    signal c_dv : signed(12 downto 0) := (others => '0');
    signal c_sv : signed(11 downto 0) := (others => '0');
    signal c_rv : signed(9 downto 0) := (others => '0');

    -- beam (stage 0)
    signal b_first : std_logic := '0';

    -- pixel pipeline
    type t_sl is array (natural range <>) of std_logic;
    signal p_first : t_sl(1 to 26) := (others => '0');
    signal p_key   : t_sl(11 to 32) := (others => '0');
    signal x9 : unsigned(18 downto 0) := (others => '0');
    signal x27 : unsigned(10 downto 0) := (others => '0');   -- integer virtual x of the stage-27 pixel
    signal a22     : unsigned(15 downto 0) := (others => '0');
    signal w22     : std_logic := '0';
    signal xs      : unsigned(15 downto 0) := x"ACE1";
    signal p6_w9   : signed(8 downto 0) := (others => '0');
    signal p7_f1   : signed(15 downto 0) := (others => '0');
    signal p7_c1   : signed(16 downto 0) := (others => '0');
    signal p8_f2   : signed(15 downto 0) := (others => '0');
    signal p8_c2   : signed(16 downto 0) := (others => '0');
    signal p9_inf  : signed(15 downto 0) := (others => '0');
    signal p9_inb  : signed(18 downto 0) := (others => '0');
    signal p9_nq   : std_logic_vector(15 downto 0) := (others => '0');
    signal p10_dl  : signed(16 downto 0) := (others => '0');
    signal p10_dlb : signed(19 downto 0) := (others => '0');
    signal p10_v, p10_vb : signed(11 downto 0) := (others => '0');
    signal p10_inf : signed(15 downto 0) := (others => '0');
    signal p10_d   : signed(13 downto 0) := (others => '0');
    signal p11_a : signed(15 downto 0) := (others => '0');
    signal p11_nb  : signed(17 downto 0) := (others => '0');
    signal p11_v   : signed(11 downto 0) := (others => '0');
    signal p11_ih  : signed(14 downto 0) := (others => '0');
    signal p11_dm  : signed(13 downto 0) := (others => '0');
    signal p12_nv  : signed(16 downto 0) := (others => '0');
    signal p12_nb  : signed(11 downto 0) := (others => '0');
    signal p12_ad  : unsigned(13 downto 0) := (others => '0');
    signal p13_nf, p13_nb : signed(11 downto 0) := (others => '0');
    signal p13_nbo : signed(12 downto 0) := (others => '0');          -- K6: Osc blobs x gain
    signal p13_rg  : unsigned(8 downto 0) := (others => '0');
    signal p14_wf, p14_wb : signed(7 downto 0) := (others => '0');
    signal p14_pm  : signed(17 downto 0) := (others => '0');
    signal p14_so, p14_ro, p14_rv : signed(11 downto 0) := (others => '0');
    signal p14_rg  : unsigned(9 downto 0) := (others => '0');
    signal p15_sn  : signed(13 downto 0) := (others => '0');
    signal p15_src : signed(11 downto 0) := (others => '0');
    signal p15_rg  : unsigned(9 downto 0) := (others => '0');
    signal p16_sq  : signed(13 downto 0) := (others => '0');
    signal p16_a1  : signed(11 downto 0) := (others => '0');
    signal p16_src : signed(11 downto 0) := (others => '0');
    signal p17_a1, p17_a2 : signed(13 downto 0) := (others => '0');
    signal p18_ds  : signed(14 downto 0) := (others => '0');
    signal p19_dev : signed(11 downto 0) := (others => '0');
    signal p19_e17 : signed(12 downto 0) := (others => '0');
    signal p20_th  : unsigned(9 downto 0) := (others => '0');
    signal p20_s1, p20_s2 : signed(13 downto 0) := (others => '0');
    signal p20_d8  : signed(9 downto 0) := (others => '0');
    signal p21_dk, p21_rk : signed(13 downto 0) := (others => '0');
    signal p22_dk8 : signed(9 downto 0) := (others => '0');
    signal p22_rk5 : signed(4 downto 0) := (others => '0');
    signal p23_sht : signed(9 downto 0) := (others => '0');
    signal p23_shr : signed(4 downto 0) := (others => '0');
    signal p24_st  : signed(13 downto 0) := (others => '0');
    signal p24_sr  : signed(8 downto 0) := (others => '0');
    signal p24_hq  : std_logic_vector(15 downto 0) := (others => '0');
    signal p25_lt, p25_ht : signed(9 downto 0) := (others => '0');
    signal p25_lr, p25_hr : signed(4 downto 0) := (others => '0');
    signal p25_dt  : signed(11 downto 0) := (others => '0');
    signal p25_cap : std_logic := '0';
    signal p26_nt  : signed(9 downto 0) := (others => '0');
    signal p24_rq  : std_logic_vector(31 downto 0) := (others => '0');
    signal p25_th, p26_th : unsigned(9 downto 0) := (others => '0');
    signal p25_rn, p26_rn : signed(9 downto 0) := (others => '0');
    signal p26_nr  : signed(4 downto 0) := (others => '0');
    signal p27_th  : unsigned(9 downto 0) := (others => '0');
    signal p27_rs  : signed(9 downto 0) := (others => '0');
    signal p28_tg  : unsigned(8 downto 0) := (others => '0');
    signal p28_rh, p29_rh, p30_rh, p31_rh : signed(9 downto 0) := (others => '0');
    signal p28_sa : signed(7 downto 0) := (others => '0');
    signal p28_xs : unsigned(2 downto 0) := (others => '0');
    signal p29_ra : unsigned(7 downto 0) := (others => '0');
    signal p31_rl : unsigned(7 downto 0) := (others => '0');
    signal p28_d   : signed(13 downto 0) := (others => '0');
    signal p29_g8  : unsigned(7 downto 0) := (others => '0');
    signal p29_b9a : signed(10 downto 0) := (others => '0');
    signal p29_vg  : unsigned(4 downto 0) := (others => '0');
    signal p29_bb  : signed(11 downto 0) := (others => '0');
    signal p29_e   : unsigned(7 downto 0) := (others => '0');
    signal p30_gp  : unsigned(12 downto 0) := (others => '0');
    signal p30_b9b : signed(11 downto 0) := (others => '0');
    signal p30_bbe : signed(12 downto 0) := (others => '0');
    signal p31_g8  : unsigned(7 downto 0) := (others => '0');
    signal p31_b9  : signed(13 downto 0) := (others => '0');
    signal p32_r, p32_g, p32_b : unsigned(7 downto 0) := (others => '0');
    signal p34_ys : unsigned(11 downto 0) := (others => '0');
    signal p34_us, p34_vs : signed(11 downto 0) := (others => '0');
    signal p35_y, p35_u, p35_v : unsigned(9 downto 0) := to_unsigned(512, 10);
    -- short delays
    type t_u8a is array (natural range <>) of unsigned(7 downto 0);
    type t_s10a is array (natural range <>) of signed(9 downto 0);
    signal p_e12, p_e18 : unsigned(7 downto 0) := (others => '0');
    signal p_rn16, p_rn20 : signed(9 downto 0) := (others => '0');
    -- output conditioning
    type t_u10 is array (natural range <>) of unsigned(9 downto 0);
    signal s_boxu, s_boxv, s_boxud, s_boxvd : unsigned(13 downto 0) := to_unsigned(4096, 14);
    signal s_y36, s_y37, s_y38, s_y39, s_y40, s_y41x, s_yf41 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u41, s_v41 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y42 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u42, s_v42 : unsigned(9 downto 0) := to_unsigned(512, 10);
    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_gav_sr   : t_bit_shift := (others => '0');   -- s_gav_sr(k) = generated avid of the stage-(k+1) pixel

begin

    ---------------------------------------------------------------------------
    -- Line RAMs (one write statement each, registered read; collision-free:
    -- the noise RAM reads 8 pixels ahead of its write, the hold RAM 5)
    ---------------------------------------------------------------------------
    p_nram : process(clk)
    begin
        if rising_edge(clk) then
            if n_we = '1' then nram(to_integer(n_wa(10 downto 1))) <= n_wd; end if;
            n_q <= nram(to_integer(n_ra(10 downto 1)));
        end if;
    end process p_nram;

    p_hram : process(clk)
    begin
        if rising_edge(clk) then
            if h_we = '1' then hram(to_integer(h_wa(10 downto 1))) <= h_wd; end if;
            h_q <= hram(to_integer(h_ra(10 downto 1)));
        end if;
    end process p_hram;

    -- a 256-deep ring that carries the live theta / deviation / red noise from
    -- stage 21 to stage 24 (written one pixel ahead of the read)
    p_rram : process(clk)
    begin
        if rising_edge(clk) then
            if r_we = '1' then rram(to_integer(c21(7 downto 0))) <= r_wd; end if;
            r_q <= rram(to_integer(h_ra(7 downto 0)));
        end if;
    end process p_rram;

    -- RGB -> YUV ROMs (registered address = stage 32, output = stage 33)
    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            rom_r <= C_ROM_R(to_integer(p32_r));
            rom_g <= C_ROM_G(to_integer(p32_g));
            rom_b <= C_ROM_B(to_integer(p32_b));
            rseq  <= C_RSEQ(to_integer(p29_ra));
        end if;
    end process p_rom;

    -- syncs: input register, ring (write at s_wc, read 43 behind), RAM register, fabric copy = 46 clocks (C_LAT)
    p_sring : process(clk)
    begin
        if rising_edge(clk) then
            s_in <= data_in.hsync_n & data_in.vsync_n & data_in.field_n & '1';
            s_wc <= s_wc + 1;
            sram(to_integer(s_wc)) <= s_in;
            s_q <= sram(to_integer(s_wc - 43));
            s_out <= s_q;
        end if;
    end process p_sring;

    -- chroma ring: u/v of stage 39 (the K5 palette's output) written at s_wc, read 6 behind -> c_old = u/v of
    -- 8 clocks earlier
    p_cring : process(clk)
    begin
        if rising_edge(clk) then
            cram(to_integer(s_wc)) <= std_logic_vector(kp_uo) & std_logic_vector(kp_vo);
            c_q <= cram(to_integer(s_wc - 6));
            c_old <= c_q;
        end if;
    end process p_cring;

    p_drings : process(clk)
    begin
        if rising_edge(clk) then
            eram(to_integer(s_wc)) <= "00000000" & std_logic_vector(p_e12);
            e_q <= eram(to_integer(s_wc - 4));
            qram(to_integer(s_wc)) <= "000000" & std_logic_vector(p_rn16);
            q_q <= qram(to_integer(s_wc - 2));
            xram(to_integer(s_wc)) <= "00000" & std_logic_vector(x9(18 downto 8));
            x_q <= xram(to_integer(s_wc - 16));
        end if;
    end process p_drings;

    ---------------------------------------------------------------------------
    -- Controls, vblank zone, glides, per-field sequencer (one serial multiplier)
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_x  : signed(10 downto 0);
        variable v_ng : signed(13 downto 0);
        variable v_p  : integer range 0 to 31;
        variable v_ph : integer range 0 to 31;
        variable v_s  : unsigned(26 downto 0);
        variable v_pr : unsigned(47 downto 0);
        variable v_sl : integer range 0 to 7;
        variable v_sp : signed(31 downto 0);
        variable v_tk : signed(14 downto 0);
        variable v_g5, v_g5q : unsigned(4 downto 0);
        variable v_pn : unsigned(3 downto 0);
    begin
        if rising_edge(clk) then
            t_ys <= f_ys(registers_in(8)(3 downto 0));
            t_s2 <= f_s2(registers_in(8)(3 downto 0));
            t_kx <= f_kx(registers_in(8)(3 downto 0));
            t_xc <= f_xc(registers_in(8)(3 downto 0));
            t_vc <= f_vc(registers_in(8)(3 downto 0));
            t_km <= f_km(registers_in(8)(3 downto 0));
            t_gb <= f_gb(registers_in(8)(3 downto 0));
            t_ty <= resize(t_ys, 12) + resize(t_ys(10 downto 1), 12) + resize(t_ys(10 downto 2), 12);

            -- vblank zone: no avid for 1024 clocks
            if data_in.avid = '1' then
                s_idle <= (others => '0');
            elsif s_idle /= 1023 then
                s_idle <= s_idle + 1;
            end if;
            if s_idle = 1023 then s_zone <= '1'; else s_zone <= '0'; end if;
            s_zone_d <= s_zone;
            s_zgo <= s_zone and not s_zone_d;
            if s_zone = '0' then
                s_zc <= (others => '0');
            elsif s_zc /= 1023 then
                s_zc <= s_zc + 1;
            end if;

            -- width: source avid pixels per line, max over the field
            s_avq <= data_in.avid;
            if data_in.avid = '1' then
                s_hcnt <= s_hcnt + 1;
            elsif s_avq = '1' then
                if s_hcnt > s_wmax then s_wmax <= s_hcnt; end if;
                s_hcnt <= (others => '0');
            end if;
            g_wm1 <= s_w - 1;

            -- K5 x 10 (step = the top 4 bits), registered every clock, read in the per-field block
            s_k5p <= shift_left(resize(unsigned(registers_in(4)), 14), 3) + shift_left(resize(unsigned(registers_in(4)), 14), 1);
            if s_zgo = '1' then
                s_w <= s_wmax; s_wmax <= (others => '0');
                -- K4 Speed: bipolar, deadband 8
                v_x := signed(resize(unsigned(registers_in(3)), 11)) - 512;
                if v_x > 7 then f_sp <= v_x - 8;
                elsif v_x < -7 then f_sp <= v_x + 8;
                else f_sp <= (others => '0'); end if;
                -- K6 Hue dropped in the K6 camera pass: colourizer phase fixed at the photo's centre
                f_base <= to_signed(220, 12);
                f_above <= registers_in(6)(0);
                -- S8 Edge (v0.7.0; was the K5 Edge knob): the old wipe law, cx = 863 + t and cy = 548 -+ |t| x 154 / 256
                -- with t = k x 2100 / 1024 - 600, evaluated at k = 267 (Corner, the old default: mosaic ~30 % of the
                -- frame) and k = 420 (Half: ~55 %); an instant flip, latched per field
                if registers_in(6)(1) = '1' then
                    f_cx <= to_signed(1124, 13); f_cy <= to_signed(391, 12);
                else
                    f_cx <= to_signed(810, 13); f_cy <= to_signed(579, 12);
                end if;
                -- K5 Palette: ten steps (step = knob x 10 / 1024); a new step is taken only an eighth of a step
                -- (13 counts) inside it, the two ends excepted.  The label index the firmware loads at start
                -- (0 = Photo) reads as step 0.  Plaid and the shared-step flag follow the NEW step in this field.
                v_pn := s_pali;
                if s_k5p(13 downto 10) /= s_pali
                   and (s_k5p(9 downto 7) /= "000" or s_k5p(13 downto 10) = 0)
                   and (s_k5p(9 downto 7) /= "111" or s_k5p(13 downto 10) = 9) then
                    v_pn := s_k5p(13 downto 10);
                end if;
                s_pali <= v_pn;
                if v_pn = 1 then f_plaid <= '1'; else f_plaid <= '0'; end if;   -- step 1 = the old S8 Red Plaid
                if v_pn >= 2 then s_kpon <= '1'; else s_kpon <= '0'; end if;
                f_flip  <= registers_in(6)(2);
                f_long  <= registers_in(6)(3);
                f_osc   <= registers_in(6)(4);
                -- the band-tear LFO clock (free-running: 1.07 .. 8.5 s per band)
                f_tt <= f_tt + 8;
            end if;
            -- tear depth: P12 above the photo's 445 (0 at or below it), x 11/32 -> 0 .. 198
            if s_g(4)(12 downto 3) > 445 then f_te <= s_g(4)(12 downto 3) - 445; else f_te <= (others => '0'); end if;
            f_a8 <= resize(shift_right(f_te, 2), 8) + resize(shift_right(f_te, 4), 8) + resize(shift_right(f_te, 5), 8);
            -- per-field motion, one add per zone clock: phase += sp * 13 / 256 band (Q24),
            -- noise scroll += sp * 2.28 lines (Q8)
            v_sp := resize(f_sp, 32);
            if s_zone = '1' and s_zc = 1 then
                f_phi0 <= f_phi0 + unsigned(v_sp sll 11); f_oy8 <= f_oy8 + unsigned(resize(f_sp, 20) sll 1);
            elsif s_zone = '1' and s_zc = 2 then
                f_phi0 <= f_phi0 + unsigned(v_sp sll 10); f_oy8 <= f_oy8 + unsigned(resize(shift_right(f_sp, 2), 20));
            elsif s_zone = '1' and s_zc = 3 then
                f_phi0 <= f_phi0 + unsigned(v_sp sll 8); f_oy8 <= f_oy8 + unsigned(resize(shift_right(f_sp, 5), 20));
            end if;

            -- glides: K1, K2, K3, P12, K6 ease 1/8 of the gap per field (deadband 4); channel 3 (was K5 Edge) idle
            if s_zone = '1' and s_zc >= 4 and s_zc < 28 then q_gon <= '1'; else q_gon <= '0'; end if;
            q_gi <= s_zc(4 downto 2) - 1; q_gph <= s_zc(1 downto 0);
            if q_gon = '1' then
                case to_integer(q_gph) is
                    when 0 =>
                        case to_integer(q_gi) is
                            when 0 => gl_k <= unsigned(registers_in(0)) & "000"; gl_o <= s_g(0);
                            when 1 => gl_k <= unsigned(registers_in(1)) & "000"; gl_o <= s_g(1);
                            when 2 => gl_k <= unsigned(registers_in(2)) & "000"; gl_o <= s_g(2);
                            when 3 => null;
                            when 4 => gl_k <= unsigned(registers_in(7)) & "000"; gl_o <= s_g(4);
                            when others => gl_k <= unsigned(registers_in(5)) & "000"; gl_o <= s_g(5);
                        end case;
                    when 1 =>
                        gl_d <= signed(resize(gl_k, 14)) - signed(resize(gl_o, 14));
                    when 2 =>
                        v_ng := signed(resize(gl_o, 14)) + shift_right(gl_d, 3);
                        gl_n <= unsigned(v_ng(12 downto 0));
                        if gl_d > 31 or gl_d < -31 then gl_w <= '1'; else gl_w <= '0'; end if;
                    when others =>
                        if gl_w = '1' then
                            case to_integer(q_gi) is
                                when 0 => s_g(0) <= gl_n;
                                when 1 => s_g(1) <= gl_n;
                                when 2 => s_g(2) <= gl_n;
                                when 3 => null;
                                when 4 => s_g(4) <= gl_n;
                                when others => s_g(5) <= gl_n;
                            end case;
                        end if;
                end case;
            end if;

            -- K6 Camera (after the glides): camera gain (Q3) k / 128 up to 50 % (x2), then 2 + (k - 512) / 512
            -- (x2.9 at 100 %), then x1.25 (K6 top +25 %: g + g / 4 rounded, one add; 512 -> 20, 1023 -> 29 = x3.6);
            -- Osc blobs x0 / 0.5 / 1 / 2
            if s_zone = '1' and s_zc = 30 then
                if s_g(5)(12) = '0' then v_g5 := s_g(5)(12 downto 8);
                else v_g5 := "10" & s_g(5)(11 downto 9); end if;
                case s_g(5)(12 downto 10) is                         -- g / 4 (rounded in the upper half)
                    when "100"         => v_g5q := to_unsigned(4, 5);
                    when "101" | "110" => v_g5q := to_unsigned(5, 5);
                    when "111"         => v_g5q := to_unsigned(6, 5);
                    when others        => v_g5q := "000" & s_g(5)(11 downto 10);
                end case;
                c_g5 <= v_g5 + v_g5q;
                if s_g(5)(12 downto 8) = 0 then c_osel <= "00";
                elsif s_g(5)(12 downto 3) < 192 then c_osel <= "01";
                elsif s_g(5)(12 downto 3) < 384 then c_osel <= "10";
                else c_osel <= "11"; end if;
            end if;

            -- serial products: slot p = zc/32 (1..15), phase 0 load, 1..22 step, 24 store
            v_p  := to_integer(s_zc(9 downto 5));
            v_ph := to_integer(s_zc(4 downto 0));
            q_p <= s_zc(9 downto 5);
            if s_zone = '1' and v_p >= 1 and v_p <= 12 and v_ph = 0 then q_ld <= '1'; else q_ld <= '0'; end if;
            if s_zone = '1' and v_p >= 1 and v_p <= 12 and v_ph >= 1 and v_ph <= 22 then q_st <= '1'; else q_st <= '0'; end if;
            for k in 1 to 12 loop
                if s_zone = '1' and v_p = k and v_ph = 24 then q_wr(k) <= '1'; else q_wr(k) <= '0'; end if;
            end loop;
            v_pr := m_h & m_l;
            if q_ld = '1' then
                m_h <= (others => '0'); m_l <= (others => '0');
                case to_integer(q_p) is
                    when 1  => m_a <= resize(f_bq, 26);                m_b <= unsigned(resize(to_signed(1024, 12) - resize(f_t10, 12), 22));
                    when 2  => m_a <= v_pr(25 downto 0);               m_b <= to_unsigned(3883, 22);
                    when 3  => m_a <= resize(f_bq, 26);                m_b <= resize(unsigned(abs(f_t10)), 22);
                    when 4  => m_a <= resize(v_pr(24 downto 0), 26);   m_b <= to_unsigned(921, 22);
                    when 5  => m_a <= resize(f_b1, 26);                m_b <= resize(t_ys, 22);
                    when 6  => m_a <= resize(t_s2, 26);                m_b <= resize(f_b2, 22);
                    when 7  => m_a <= resize(1023 - s_g(2)(12 downto 3), 26); m_b <= resize(1023 - s_g(2)(12 downto 3), 22);
                    when 8  => m_a <= resize(v_pr(19 downto 0), 26);   m_b <= to_unsigned(8732, 22);
                    when 9  => m_a <= resize(f_inc, 26);               m_b <= resize(t_kx, 22);
                    -- slots 10 and 11 (the K5 Edge wipe products) are idle since v0.7.0: they load slot 12's
                    -- operands and nothing stores the product
                    when others => m_a <= resize(s_g(4)(12 downto 3), 26); m_b <= resize(t_km, 22);
                end case;
            end if;
            if q_st = '1' then
                if m_b(0) = '1' then v_s := resize(m_h, 27) + resize(m_a, 27); else v_s := resize(m_h, 27); end if;
                m_h <= v_s(26 downto 1);
                m_l <= v_s(0) & m_l(21 downto 1);
                m_b <= '0' & m_b(21 downto 1);
            end if;
            v_pr := m_h & m_l;
            if q_wr(2)  = '1' then f_b1  <= v_pr(37 downto 16); end if;
            if q_wr(4)  = '1' then f_b2  <= v_pr(33 downto 16); end if;
            if q_wr(5)  = '1' then f_f0 <= v_pr(31 downto 8); end if;
            if q_wr(6)  = '1' then
                -- negative taper: K < 0 (two's complement); the half-step correction stays an add
                -- (its sign error is |K| on F0, about 1/1000 of a band over the frame)
                f_f0 <= f_f0 + resize(v_pr(37 downto 24), 24);
                if f_kneg = '1' then f_kk <= to_unsigned(0, 24) - resize(v_pr(37 downto 23), 24);
                else f_kk <= resize(v_pr(37 downto 23), 24); end if;
            end if;
            if q_wr(8)  = '1' then f_inc <= to_unsigned(137, 14) + v_pr(33 downto 20); end if;
            if q_wr(9)  = '1' then f_incp <= v_pr(22 downto 8); end if;
            if q_wr(12) = '1' then f_gp  <= v_pr(16 downto 6); end if;
            -- K1: 4 .. 64 bands per frame (linear, Q8 / 4); K2: taper (k - 512) x 13/8 = -0.81 .. 0 .. +0.81
            -- (the photo's 427 at k = 775)
            f_bq  <= to_unsigned(1024, 15) + resize(shift_left(resize(s_g(0)(12 downto 3), 15), 4) - resize(s_g(0)(12 downto 3), 15), 15);
            -- (k - 512) x 13 / 8 as (13 k - 6656) / 8 on the unsigned knob (bit-exact): the signed form
            -- added two copies of one sign bit (a CARRY with I0 = I1), which hangs nextpnr router1
            v_tk := signed(shift_left(resize(s_g(1)(12 downto 3), 15), 3) + shift_left(resize(s_g(1)(12 downto 3), 15), 2)
                           + resize(s_g(1)(12 downto 3), 15)) - 6656;
            v_tk := shift_right(v_tk, 3);
            f_t10 <= v_tk(10 downto 0);
            f_kneg <= f_t10(10);

            -- derived per-field values (settle long before the line engine reads them)
            f_ncy <= -f_cy;
            -- P12 depth as a 5-bit mantissa and a shift
            if f_gp(10) = '1' then f_ge <= to_unsigned(6, 3); f_gm <= f_gp(10 downto 6);
            elsif f_gp(9) = '1' then f_ge <= to_unsigned(5, 3); f_gm <= f_gp(9 downto 5);
            elsif f_gp(8) = '1' then f_ge <= to_unsigned(4, 3); f_gm <= f_gp(8 downto 4);
            elsif f_gp(7) = '1' then f_ge <= to_unsigned(3, 3); f_gm <= f_gp(7 downto 3);
            elsif f_gp(6) = '1' then f_ge <= to_unsigned(2, 3); f_gm <= f_gp(6 downto 2);
            elsif f_gp(5) = '1' then f_ge <= to_unsigned(1, 3); f_gm <= f_gp(5 downto 1);
            else f_ge <= to_unsigned(0, 3); f_gm <= f_gp(4 downto 0); end if;
            if f_inc > 5461 then v_sl := 1;
            elsif f_inc > 2731 then v_sl := 2;
            elsif f_inc > 1365 then v_sl := 3;
            else v_sl := 4; end if;
            v_sl := v_sl - to_integer(t_xc);
            if v_sl < 1 then v_sl := 1; end if;
            f_sl <= to_unsigned(v_sl, 3);
            -- pole selects
            if t_xc = 2 then
                if f_long = '1' then f_fx <= to_unsigned(5, 3); f_fxr <= to_unsigned(16, 7);
                else f_fx <= to_unsigned(3, 3); f_fxr <= to_unsigned(4, 7); end if;
            else
                if f_long = '1' then f_fx <= to_unsigned(6, 3); f_fxr <= to_unsigned(32, 7);
                else f_fx <= to_unsigned(4, 3); f_fxr <= to_unsigned(8, 7); end if;
            end if;
            f_bx <= to_unsigned(7, 3) - resize(t_xc, 3);
            case to_integer(t_xc) is
                when 0 => f_bxr <= to_unsigned(64, 7);
                when 1 => f_bxr <= to_unsigned(32, 7);
                when others => f_bxr <= to_unsigned(16, 7);
            end case;
            case to_integer(t_vc) is
                when 0 => f_by <= to_unsigned(5, 3); f_byr <= to_unsigned(16, 5);
                when 1 => f_by <= to_unsigned(4, 3); f_byr <= to_unsigned(8, 5);
                when others => f_by <= to_unsigned(3, 3); f_byr <= to_unsigned(4, 5);
            end case;
            case to_integer(t_vc) is
                when 0 =>
                    if f_long = '1' then f_fy0 <= to_unsigned(4, 3); f_fy0r <= to_unsigned(8, 4);
                    else f_fy0 <= to_unsigned(3, 3); f_fy0r <= to_unsigned(4, 4); end if;
                when 1 =>
                    if f_long = '1' then f_fy0 <= to_unsigned(3, 3); f_fy0r <= to_unsigned(4, 4);
                    else f_fy0 <= to_unsigned(2, 3); f_fy0r <= to_unsigned(2, 4); end if;
                when others =>
                    if f_long = '1' then f_fy0 <= to_unsigned(2, 3); f_fy0r <= to_unsigned(2, 4);
                    else f_fy0 <= to_unsigned(1, 3); f_fy0r <= to_unsigned(1, 4); end if;
            end case;
            if t_xc = 0 then f_cs <= '1'; else f_cs <= '0'; end if;

            s_gav_sr(0) <= g_avid;
            for i in 1 to C_LAT - 1 loop
                s_gav_sr(i) <= s_gav_sr(i - 1);
            end loop;
        end if;
    end process p_ctrl;

    -- Generated avid (parity-locked start 2/3 clocks after the source's avid
    -- rise, field-latched width)
    ---------------------------------------------------------------------------
    p_gavid : process(clk)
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
            if g_pc = 15 then g_par <= '1';
            elsif g_pc = 0 then g_par <= '0'; end if;
            if g_start = '1' then
                g_avid <= '1';
                g_cnt  <= (others => '0');
            elsif g_avid = '1' then
                g_cnt <= g_cnt + 1;
                if g_cnt = g_wm1 or g_hsr = '1' then
                    g_avid <= '0';
                end if;
            end if;
        end if;
    end process p_gavid;
    g_start <= '1' when (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') else '0';


    ---------------------------------------------------------------------------
    -- Per-line engine: at the source avid fall (and once late in the vblank
    -- zone for line 0) it computes the next line: band index and seam, step,
    -- band hashes, line noise seed, the diagonal; committed at the avid rise
    ---------------------------------------------------------------------------
    p_line : process(clk)
        variable v_j : signed(11 downto 0);
        variable v_o : signed(10 downto 0);
        variable v_n : unsigned(7 downto 0);
        variable v_cl : std_logic;
        variable v_ad : signed(23 downto 0);
    begin
        if rising_edge(clk) then
            -- line 0: phase, step, the diagonal (cx - 1.75 cy, one add per zone clock)
            -- (the add select is registered a clock ahead)
            q_tgo <= '0';
            if s_zone = '1' and s_zc = 686 then q_tgo <= '1'; q_tsel <= "01";
            elsif s_zone = '1' and s_zc = 687 then q_tgo <= '1'; q_tsel <= "10";
            elsif s_zone = '1' and s_zc = 688 then q_tgo <= '1'; q_tsel <= "11";
            elsif le_st = 59 then q_tgo <= '1'; q_tsel <= "00"; end if;
            case q_tsel is
                when "01" => v_ad := resize(f_ncy, 24) sll 8;
                when "10" => v_ad := resize(f_ncy, 24) sll 7;
                when "11" => v_ad := resize(f_ncy, 24) sll 6;
                when others => v_ad := signed(resize(t_ty, 24));
            end case;
            if s_zone = '1' and s_zc = 686 then
                ln_ph <= f_phi0; ln_f <= f_f0; ln_thr <= resize(f_cx, 24) sll 8;
                ln_yv <= (others => '0'); ln_line <= (others => '0');
                le_first <= '1';
            elsif q_tgo = '1' then
                ln_thr <= ln_thr + v_ad;
            end if;

            -- the engine runs 34..60 clocks after the source avid fall (the last pixels of the
            -- line have left every stage that reads l_*), writing the next line's l_* directly
            if s_zone = '1' and s_zc = 700 then
                le_st <= to_unsigned(1, 6);
            elsif data_in.avid = '0' and s_avq = '1' then
                le_st <= to_unsigned(1, 6);
            elsif le_st /= 0 then
                if le_st = 60 then le_st <= (others => '0'); else le_st <= le_st + 1; end if;
            end if;

            v_n := ln_ph(31 downto 24);
            if v_n(2 downto 0) = "000" then v_cl := '1'; else v_cl := '0'; end if;
            case to_integer(le_st) is
                when 35 =>
                    if le_first = '1' or v_n /= ln_np then l_bst <= '1'; else l_bst <= '0'; end if;
                    if signed('0' & ln_yv(19 downto 8)) > resize(f_cy, 13) then l_kline <= '1'; else l_kline <= '0'; end if;
                    l_clean <= v_cl;
                    l_step <= v_n(2 downto 0);
                    hu <= (v_n & v_n) + C_SALT1;                                     -- band hash 1 (n * 257)
                when 36 | 42 | 48 | 54 => hu <= hr2(hu);
                    if le_st = 42 then   -- tear: the triangle of the band's LFO phase, -512 .. 511
                        if le_tp(11) = '1' then le_tr <= signed(not le_tp(10 downto 1)) xor "1000000000";
                        else le_tr <= signed(le_tp(10 downto 1)) xor "1000000000"; end if;
                        le_acc <= (others => '0'); le_b <= f_a8;
                    end if;
                when 37 | 43 | 49 | 55 => hu <= hr3(hu);
                when 38 | 44 | 50 | 56 => hu <= hr4(hu);
                when 39 | 45 | 51 | 57 => hu <= hr5(hu);
                when 40 | 46 | 52 | 58 => hu <= hr6(hu);
                when 41 =>
                    v_o := signed(resize(hu(7 downto 0), 11)) - 128;
                    v_o := v_o(9 downto 0) & '0';
                    if l_clean = '1' then v_o := v_o + 102; end if;
                    l_off <= v_o;
                    -- 5 (h - 128) / 16 as (5 h - 640) / 16 on the unsigned h (bit-exact, v0.7.0; the sign-extended
                    -- (v sll 2) + v put one net on two inputs of a LUT: the router1 self-add hang)
                    v_j := signed(resize(hu(15 downto 8), 12) + shift_left(resize(hu(15 downto 8), 12), 2)) - 640;
                    v_j := shift_right(v_j, 4);
                    l_jit <= v_j(7 downto 0);
                    hu <= hu + C_SALT2;                                              -- band hash 2
                    -- tear LFO phase: the field clock x 1/2/4/8 (per band) + a per-band phase
                    case hu(9 downto 8) is
                        when "00" => le_tp <= f_tt + (hu(15 downto 10) & "000000");
                        when "01" => le_tp <= (f_tt(10 downto 0) & '0') + (hu(15 downto 10) & "000000");
                        when "10" => le_tp <= (f_tt(9 downto 0) & "00") + (hu(15 downto 10) & "000000");
                        when others => le_tp <= (f_tt(8 downto 0) & "000") + (hu(15 downto 10) & "000000");
                    end case;
                when 47 =>
                    l_shp <= hu(7 downto 0);
                    hu <= resize((ln_line + f_oy8(19 downto 8)) and x"FFF", 16) + x"2B7E";   -- line seed
                when 53 =>
                    hu <= hu + x"51F1";
                when 59 =>
                    l_seed <= hu;
                when 60 =>
                    ln_np <= v_n; le_first <= '0';
                    ln_ph <= ln_ph + resize(ln_f, 32);
                    ln_f  <= ln_f + f_kk;
                    ln_yv <= ln_yv + resize(t_ys, 20);
                    ln_line <= ln_line + 1;
                when others => null;
            end case;
            -- tear: serial product triangle x depth, one bit per clock (states 43 .. 50)
            if le_st >= 43 and le_st <= 50 then
                if le_b(0) = '1' then
                    le_acc <= shift_right(le_acc + shift_left(resize(le_tr, 19), 8), 1);
                else
                    le_acc <= shift_right(le_acc, 1);
                end if;
                le_b <= '0' & le_b(7 downto 1);
            end if;
            -- the diagonal for this line, torn sideways by the band's offset (+-396 px at full depth)
            if le_st = 51 then
                l_thr <= resize(shift_right(ln_thr, 8), 14) + resize(le_acc(17 downto 8), 14);
            end if;
        end if;
    end process p_line;

    ---------------------------------------------------------------------------
    -- Camera (source time, ~12 px ahead of the beam: invisible in a smear):
    -- luma smeared along the line, held through the blanking
    ---------------------------------------------------------------------------
    p_cam : process(clk)
        variable v_d : signed(14 downto 0);
        variable v_g : signed(13 downto 0);
        variable v_r : signed(14 downto 0);
        variable v_cu : unsigned(12 downto 0);
        variable v_r16 : signed(15 downto 0);
    begin
        if rising_edge(clk) then
            c_y <= unsigned(data_in.y);
            c_av <= data_in.avid; c_avq <= c_av;
            if c_av = '1' and c_avq = '0' then
                c_sm <= c_y & "0000";
            elsif c_av = '1' then
                v_d := signed(resize(c_y & "0000", 15)) - signed(resize(c_sm, 15));
                if f_cs = '1' then v_d := shift_right(v_d + 4, 3); else v_d := shift_right(v_d + 2, 2); end if;
                v_d := signed(resize(c_sm, 15)) + v_d;
                c_sm <= unsigned(v_d(13 downto 0));
            end if;
            -- K6 Camera: (luma - black) x gain (Q3, its own stage), then the shipped -438 offset,
            -- so 0 = a black input and gain 8 = the shipped terms exactly
            c_dl <= signed(resize(c_sm(13 downto 4), 11)) - 64;
            c_dgp <= c_dl * signed('0' & c_g5);
            v_g := resize(shift_right(c_dgp, 3), 14) - 438;
            if v_g > 2900 then c_dv <= to_signed(2900, 13); else c_dv <= v_g(12 downto 0); end if;
            c_sv <= resize(shift_right(c_dv, 1) + shift_right(c_dv, 3) + shift_right(c_dv, 4), 12);
            -- 3 c_dv / 8 as (3 (c_dv + 4096) - 12288) / 8 on the offset-binary operand (bit-exact, v0.7.0): the
            -- sign-extended c_dv + 2 c_dv put the sign net on two inputs of one LUT (the router1 self-add hang)
            v_cu := unsigned(not c_dv(12) & c_dv(11 downto 0));
            v_r16 := signed(resize(v_cu, 16) + shift_left(resize(v_cu, 16), 1)) - 12288;
            v_r := resize(shift_right(v_r16, 3), 15);
            if v_r > 383 then c_rv <= to_signed(383, 10);
            elsif v_r < -383 then c_rv <= to_signed(-383, 10);
            else c_rv <= v_r(9 downto 0); end if;
        end if;
    end process p_cam;

    ---------------------------------------------------------------------------
    -- Beam: the first-pixel flag (virtual x is rebuilt at stages 9 and 27)
    ---------------------------------------------------------------------------
    p_beam : process(clk)
    begin
        if rising_edge(clk) then
            if g_start = '1' then
                b_first <= '1';
            elsif g_avid = '1' then
                b_first <= '0';
            end if;
        end if;
    end process p_beam;

    ---------------------------------------------------------------------------
    -- Pixel path
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_t   : signed(15 downto 0);
        variable v_s   : signed(15 downto 0);
        variable v_b   : signed(16 downto 0);
        variable v_c   : signed(19 downto 0);
        variable v_cx  : signed(17 downto 0);
        variable v_w16 : std_logic_vector(15 downto 0);
        variable v_n   : signed(16 downto 0);
        variable v_n2  : signed(16 downto 0);
        variable v_10  : signed(9 downto 0);
        variable v_11  : signed(11 downto 0);
        variable v_12  : signed(12 downto 0);
        variable v_13  : signed(13 downto 0);
        variable v_9   : signed(8 downto 0);
        variable v_e   : unsigned(7 downto 0);
        variable v_h16 : unsigned(15 downto 0);
        variable v_wu  : unsigned(8 downto 0);
        variable v_th  : unsigned(10 downto 0);
        variable v_a   : unsigned(16 downto 0);
        variable v_u   : signed(21 downto 0);
        variable v_d, v_d2 : signed(14 downto 0);
        variable v_g   : unsigned(12 downto 0);
        variable v_y   : unsigned(11 downto 0);
        variable v_sy  : unsigned(11 downto 0);
        variable v_sc  : unsigned(14 downto 0);
        variable v_dly : unsigned(9 downto 0);
        variable v_ix  : unsigned(10 downto 0);
        variable v_rd, v_rn : signed(9 downto 0);
        -- offset-binary copies (x + 2^(w-1): the sign bit inverted) for the bit-exact self-add rewrites (v0.7.0)
        variable v_cu2 : unsigned(16 downto 0);
        variable v_bu  : unsigned(12 downto 0);
        variable v_so  : signed(17 downto 0);
        variable v_du  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- 1..5: (the key is formed at stage 11 from the stage-10 d)
            -- 6: white noise: xorshift16 (7, 9, 8), seeded per line by the line hash; odd-symmetric 9 bits
            if p_first(5) = '1' then v_h16 := l_seed(15 downto 1) & '1'; else v_h16 := xs; end if;
            v_h16 := v_h16 xor (v_h16(8 downto 0) & "0000000");
            v_h16 := v_h16 xor ("000000000" & v_h16(15 downto 9));
            v_h16 := v_h16 xor (v_h16(7 downto 0) & "00000000");
            xs <= v_h16;
            v_e := v_h16(15 downto 8);
            v_wu := (not v_e(7)) & v_e(6 downto 0) & '1';
            p6_w9 <= signed(v_wu);

            -- 7: x IIRs, first poles (fine: input rounded; big: floor); noise RAM read address
            if p_first(6) = '1' then v_t := (others => '0'); else v_t := p7_f1; end if;
            v_s := shift_left(resize(p6_w9, 16), 5) + signed(resize(f_fxr, 16)) - v_t;
            case to_integer(f_fx) is
                when 3 => v_s := shift_right(v_s, 3);
                when 4 => v_s := shift_right(v_s, 4);
                when 5 => v_s := shift_right(v_s, 5);
                when others => v_s := shift_right(v_s, 6);
            end case;
            p7_f1 <= v_t + v_s;
            if p_first(6) = '1' then v_b := (others => '0'); else v_b := p7_c1; end if;
            v_w16 := std_logic_vector(p6_w9) & std_logic_vector(f_bxr);
            v_cx := resize(signed(v_w16), 18) - resize(v_b, 18);   -- (w << 7) + round
            case to_integer(f_bx) is
                when 5 => v_cx := shift_right(v_cx, 5);
                when 6 => v_cx := shift_right(v_cx, 6);
                when others => v_cx := shift_right(v_cx, 7);
            end case;
            p7_c1 <= v_b + resize(v_cx, 17);
            if p_first(6) = '1' then n_ra <= (others => '0'); else n_ra <= n_ra + 1; end if;

            -- 8: x IIRs, second poles (floor)
            if p_first(7) = '1' then v_t := (others => '0'); else v_t := p8_f2; end if;
            v_s := p7_f1 - v_t;
            case to_integer(f_fx) is
                when 3 => v_s := shift_right(v_s, 3);
                when 4 => v_s := shift_right(v_s, 4);
                when 5 => v_s := shift_right(v_s, 5);
                when others => v_s := shift_right(v_s, 6);
            end case;
            p8_f2 <= v_t + v_s;
            if p_first(7) = '1' then v_b := (others => '0'); else v_b := p8_c2; end if;
            v_cx := resize(p7_c1, 18) - resize(v_b, 18) + signed(resize(f_bxr, 18));
            case to_integer(f_bx) is
                when 5 => v_cx := shift_right(v_cx, 5);
                when 6 => v_cx := shift_right(v_cx, 6);
                when others => v_cx := shift_right(v_cx, 7);
            end case;
            p8_c2 <= v_b + resize(v_cx, 17);

            -- 9: inputs to the vertical IIRs; RAM data (fabric copy); x of the stage-9 pixel
            p9_inf <= p8_f2;
            -- x 3 and x 1.5 on p8_c2 + 65536 (offset binary), less 3 x / 1.5 x 65536: bit-exact (v0.7.0); the
            -- sign-extended 2x + x / x + x/2 put the sign net on two inputs of one LUT (router1 self-add hang)
            v_cu2 := unsigned(not p8_c2(16) & p8_c2(15 downto 0));
            case to_integer(t_gb) is
                when 0 => p9_inb <= shift_left(resize(p8_c2, 19), 2);
                when 1 => p9_inb <= resize(signed(resize(v_cu2, 20) + shift_left(resize(v_cu2, 20), 1)) - 196608, 19);
                when 2 => p9_inb <= shift_left(resize(p8_c2, 19), 1);
                when 3 => p9_inb <= resize(signed(resize(v_cu2, 20) + resize(shift_right(v_cu2, 1), 20)) - 98304, 19);
                when others => p9_inb <= resize(p8_c2, 19);
            end case;
            p9_nq <= n_q;
            if p_first(8) = '1' then
                if f_flip = '1' then x9 <= to_unsigned(1919 * 256, 19); else x9 <= (others => '0'); end if;
            elsif f_flip = '1' then x9 <= x9 - t_kx; else x9 <= x9 + t_kx; end if;

            -- 10: differences against the stored line (states x16); d for the ridge / edge
            p10_v  <= shift_left(resize(signed(p9_nq(15 downto 8)), 12), 4);
            p10_vb <= shift_left(resize(signed(p9_nq(7 downto 0)), 12), 4);
            p10_dl  <= resize(p9_inf, 17) - shift_left(resize(signed(p9_nq(15 downto 8)), 17), 4);
            p10_dlb <= resize(p9_inb, 20) - shift_left(resize(signed(p9_nq(7 downto 0)), 20), 4);
            p10_inf <= p9_inf;
            p10_d <= signed(resize(x9(18 downto 8), 14)) - l_thr;

            -- 11: vertical IIR terms (rounded); ridge distance; edge
            v_n := p10_dl + signed(resize(f_fy0r, 17));
            case to_integer(f_fy0) is
                when 1 => v_n := shift_right(v_n, 1);
                when 2 => v_n := shift_right(v_n, 2);
                when 3 => v_n := shift_right(v_n, 3);
                when others => v_n := shift_right(v_n, 4);
            end case;
            p11_a <= resize(v_n, 16);
            v_c := p10_dlb + signed(resize(f_byr, 20));
            case to_integer(f_by) is
                when 3 => v_c := shift_right(v_c, 3);
                when 4 => v_c := shift_right(v_c, 4);
                when others => v_c := shift_right(v_c, 5);
            end case;
            p11_nb <= resize(p10_vb, 18) + resize(v_c, 18);
            p11_v <= p10_v;
            p11_ih <= resize(shift_right(p10_inf, 1), 15);
            p11_dm <= p10_d - 90;
            -- the mosaic key (Mosaic Above: inverted)
            if l_kline = '1' and p10_d < resize(l_jit, 14) then p_key(11) <= not f_above; else p_key(11) <= f_above; end if;
            if l_kline = '0' then p_e12 <= (others => '0');
            elsif p10_d < 0 then p_e12 <= to_unsigned(128, 8);
            elsif p10_d < 128 then p_e12 <= to_unsigned(128, 8) - unsigned(p10_d(7 downto 0));
            else p_e12 <= (others => '0'); end if;

            -- 12: the new fine state (restarted at every band seam); big state saturated; |d - 90|
            if l_bst = '1' then
                p12_nv <= resize(p11_ih, 17);
            else
                p12_nv <= resize(p11_v, 17) + resize(p11_a, 17);
            end if;
            p12_nb <= sats(p11_nb, 12);
            p12_ad <= unsigned(abs(p11_dm));

            -- 13: fine state saturated; ridge
            p13_nf <= sats(p12_nv, 12);
            p13_nb <= p12_nb;
            case to_integer(c_osel) is
                when 0 => p13_nbo <= (others => '0');
                when 1 => p13_nbo <= resize(shift_right(p12_nb, 1), 13);
                when 2 => p13_nbo <= resize(p12_nb, 13);
                when others => p13_nbo <= shift_left(resize(p12_nb, 13), 1);
            end case;
            if p12_ad < 384 then p13_rg <= to_unsigned(384, 9) - resize(p12_ad(8 downto 0), 9);
            else p13_rg <= (others => '0'); end if;

            -- 14: stored copies (x16, rounded); P12 depth product (split); Osc / camera terms
            v_12 := shift_right(resize(p13_nf, 13) + 8, 4);
            if v_12 > 127 then p14_wf <= to_signed(127, 8); else p14_wf <= v_12(7 downto 0); end if;
            v_12 := shift_right(resize(p13_nb, 13) + 8, 4);
            if v_12 > 127 then p14_wb <= to_signed(127, 8); else p14_wb <= v_12(7 downto 0); end if;
            p14_pm <= p13_nf * signed('0' & f_gm);
            -- 9 x / 32 and x / 8 + x / 64 on p13_nbo + 4096 (offset binary), less the offset's share: bit-exact
            -- (v0.7.0); the sign-extended sums put the sign net on two inputs of one LUT (router1 self-add hang)
            v_bu := unsigned(not p13_nbo(12) & p13_nbo(11 downto 0));
            v_so := signed(resize(v_bu, 18) + shift_left(resize(v_bu, 18), 3)) - 36864;
            p14_so <= resize(shift_right(v_so, 5), 12);
            v_13 := signed(resize(shift_right(v_bu, 3), 14) + resize(shift_right(v_bu, 6), 14)) - 576;
            if v_13 > 511 then p14_ro <= to_signed(511, 12);
            elsif v_13 < -511 then p14_ro <= to_signed(-511, 12);
            else p14_ro <= resize(v_13, 12); end if;
            p14_rv <= resize(c_rv, 12) + shift_right(p13_nb, 4);
            p14_rg <= resize(p13_rg, 10) + resize(p13_rg(8 downto 3), 10);

            -- 15: noise RAM write; sigma * N; source select
            if p_first(14) = '1' then v_ix := (others => '0'); else v_ix := n_wa + 1; end if;
            n_wa <= v_ix;
            n_wd <= std_logic_vector(p14_wf) & std_logic_vector(p14_wb);
            n_we <= s_gav_sr(13) and not v_ix(0);
            case to_integer(f_ge) is
                when 0 => v_n := resize(shift_right(p14_pm, 10), 17);
                when 1 => v_n := resize(shift_right(p14_pm, 9), 17);
                when 2 => v_n := resize(shift_right(p14_pm, 8), 17);
                when 3 => v_n := resize(shift_right(p14_pm, 7), 17);
                when 4 => v_n := resize(shift_right(p14_pm, 6), 17);
                when 5 => v_n := resize(shift_right(p14_pm, 5), 17);
                when others => v_n := resize(shift_right(p14_pm, 4), 17);
            end case;
            p15_sn <= resize(v_n, 14);
            if f_osc = '1' then
                p15_src <= p14_so;
                p_rn16 <= p14_ro(9 downto 0);
            else
                p15_src <= resize(c_sv, 12);
                p_rn16 <= p14_rv(9 downto 0);
            end if;
            p15_rg <= p14_rg;

            -- 16: quiet strips; ridge + band offset
            if l_clean = '1' then p16_sq <= shift_right(p15_sn, 2); else p16_sq <= p15_sn; end if;
            p16_a1 <= signed(resize(p15_rg, 12)) + resize(l_off, 12);
            p16_src <= p15_src;
            -- 17
            p17_a1 <= resize(p16_a1, 14);
            p17_a2 <= p16_sq + resize(p16_src, 14);
            -- 18
            p18_ds <= resize(p17_a1, 15) + resize(p17_a2, 15);
            -- 19: the deviation; edge x 17
            p19_dev <= sats(p18_ds, 12);
            p19_e17 <= signed(shift_left(resize(p_e18, 13), 4)) + signed(resize(p_e18, 13));
            -- 20: theta (live); key-path gain partial sums; Q8 copy
            v_th := unsigned(resize(f_base, 11) + resize(p19_dev, 11) + resize(p19_e17, 11));
            p20_th <= v_th(9 downto 0);
            -- the same partial sums on p19_dev + 2048 (offset binary), less the offset's share: bit-exact (v0.7.0;
            -- the sign-extended sums put the sign net on two inputs of one LUT, the router1 self-add hang)
            v_du := unsigned(not p19_dev(11) & p19_dev(10 downto 0));
            p20_s1 <= signed(resize(v_du, 14) + resize(shift_right(v_du, 2), 14)) - 2560;
            p20_s2 <= signed(resize(shift_right(v_du, 3), 14) + resize(shift_right(v_du, 5), 14)) - 320;
            v_11 := shift_right(p19_dev, 2);
            p20_d8 <= v_11(9 downto 0);
            -- 21: key-path value; red noise x 1.40625; hold RAM read address
            p21_dk <= p20_s1 + p20_s2;
            p21_rk <= resize(p_rn20, 14) + resize(shift_right(p_rn20, 2), 14)
                      + resize(shift_right(p_rn20, 3), 14) + resize(shift_right(p_rn20, 5), 14);
            if p_first(20) = '1' then c21 <= (others => '0'); else c21 <= c21 + 1; end if;
            r_wd <= std_logic_vector(p20_th) & std_logic_vector(p20_d8) & std_logic_vector(p_rn20) & "00";
            r_we <= '1';
            -- 22: Q8 / 5-bit key values; the block clock
            p22_dk8 <= sats(shift_right(p21_dk, 2), 10);
            p22_rk5 <= sats(shift_right(p21_rk, 3), 5);
            if p_first(21) = '1' then h_ra <= (others => '0'); else h_ra <= h_ra + 1; end if;
            if p_first(21) = '1' then
                v_a := shift_left(resize(l_shp, 17), 8) + resize(f_incp, 17);
            else
                v_a := resize(a22, 17) + resize(f_incp, 17);
            end if;
            a22 <= v_a(15 downto 0); w22 <= v_a(16);
            -- 23: sample-and-hold at the block clock
            if p_first(22) = '1' or w22 = '1' then
                p23_sht <= p22_dk8;
                p23_shr <= p22_rk5;
            end if;
            -- 24: slew; hold RAM data (fabric copy)
            if p_first(23) = '1' then
                p24_st <= shift_left(resize(p23_sht, 14), 4);
                p24_sr <= shift_left(resize(p23_shr, 9), 4);
            else
                v_13 := shift_left(resize(p23_sht, 14), 4) - p24_st;
                v_9 := shift_left(resize(p23_shr, 9), 4) - p24_sr;
                case to_integer(f_sl) is
                    when 1 => v_13 := shift_right(v_13, 1); v_9 := shift_right(v_9, 1);
                    when 2 => v_13 := shift_right(v_13, 2); v_9 := shift_right(v_9, 2);
                    when 3 => v_13 := shift_right(v_13, 3); v_9 := shift_right(v_9, 3);
                    when others => v_13 := shift_right(v_13, 4); v_9 := shift_right(v_9, 4);
                end case;
                p24_st <= p24_st + v_13;
                p24_sr <= p24_sr + v_9;
            end if;
            p24_hq <= h_q;
            p24_rq <= r_q;
            -- 25: hold: live value, capture (band start or entering the key), drift
            v_13 := shift_right(p24_st, 4);
            v_9 := shift_right(p24_sr, 4);
            v_rd := signed(p24_rq(21 downto 12));
            v_rn := signed(p24_rq(11 downto 2));
            if p_key(24) = '1' then
                p25_lt <= v_13(9 downto 0); p25_lr <= v_9(4 downto 0); v_10 := v_13(9 downto 0);
            else
                p25_lt <= v_rd; p25_lr <= sats(shift_right(v_rn, 3), 5); v_10 := v_rd;
            end if;
            p25_th <= unsigned(p24_rq(31 downto 22)); p25_rn <= v_rn;
            p25_ht <= signed(p24_hq(15 downto 6));
            p25_hr <= signed(p24_hq(5 downto 1));
            p25_dt <= resize(v_10, 12) - resize(signed(p24_hq(15 downto 6)), 12) + 32;
            if l_bst = '1' or (p_key(24) = '1' and p24_hq(0) = '0') then p25_cap <= '1'; else p25_cap <= '0'; end if;
            -- 26: the new held values
            p26_th <= p25_th; p26_rn <= p25_rn;
            if p25_cap = '1' then
                p26_nt <= p25_lt; p26_nr <= p25_lr;
            else
                p26_nt <= sats(resize(p25_ht, 12) + shift_right(p25_dt, 6), 10);
                p26_nr <= p25_hr;
            end if;
            -- 27: hold RAM write; theta select; red noise select
            if p_first(26) = '1' then v_ix := (others => '0'); else v_ix := h_wa + 1; end if;
            h_wa <= v_ix;
            h_wd <= std_logic_vector(p26_nt) & std_logic_vector(p26_nr) & p_key(26);
            h_we <= s_gav_sr(25) and not v_ix(0);
            if p_key(26) = '1' then
                v_th := unsigned(resize(f_base, 11) - 246 + shift_left(resize(p26_nt, 11), 2));
                p27_th <= v_th(9 downto 0);
                p27_rs <= shift_left(resize(p26_nr, 10), 3);
            elsif l_clean = '1' then
                v_th := unsigned(resize(f_base, 11) + shift_left(resize(p26_nt, 11), 2));
                p27_th <= v_th(9 downto 0);
                p27_rs <= shift_left(resize(p26_nr, 10), 3);
            else
                p27_th <= p26_th;
                p27_rs <= p26_rn;
            end if;
            x27 <= unsigned(x_q(10 downto 0));   -- x9 through the x ring (18 clocks)
            -- 28: fold; red noise x 45 (partials); d for the colour ramps
            if p27_th(9) = '1' then p28_tg <= 511 - p27_th(8 downto 0); else p28_tg <= p27_th(8 downto 0); end if;
            p28_rh <= shift_right(p27_rs, 1);
            v_12 := signed(resize(x27, 13)) - 960;
            v_13 := resize(shift_right(v_12, 5), 14) + resize(shift_right(v_12, 6), 14) + resize(shift_right(v_12, 8), 14);
            p28_sa <= v_13(7 downto 0);
            if f_plaid = '1' then p28_xs <= x27(10 downto 8); else p28_xs <= (others => '0'); end if;
            p28_d <= signed(resize(x27, 14)) - l_thr;
            -- 29: green level, blue fold, red noise; green VCA, blue bias, edge
            if p28_tg < 77 then p29_g8 <= (others => '0');
            else p29_g8 <= resize(shift_right(p28_tg - 77, 1), 8); end if;
            p29_b9a <= signed(resize(511 - p28_tg, 11)) - 51;
            p29_ra <= ((l_step + p28_xs) & "00000") + unsigned(p28_sa);   -- Plaid: + one step per 256 px
            p29_rh <= p28_rh;
            v_d := to_signed(1550, 15) - resize(p28_d, 15);
            if p_key(28) = '1' then p29_vg <= (others => '1');
            elsif v_d < 0 then p29_vg <= (others => '0');
            elsif v_d(14 downto 10) /= 0 then p29_vg <= (others => '1');
            else p29_vg <= unsigned(v_d(9 downto 5)); end if;
            v_d := to_signed(400, 15) - resize(p28_d, 15);
            v_d2 := to_signed(850, 15) - resize(p28_d, 15);
            if v_d > 0 then p29_bb <= resize(shift_right(v_d, 1), 12);
            elsif v_d2 < 0 then p29_bb <= resize(shift_right(v_d2, 1), 12);
            else p29_bb <= (others => '0'); end if;
            if l_kline = '0' then p29_e <= (others => '0');
            elsif p28_d < 0 then p29_e <= to_unsigned(128, 8);
            elsif p28_d < 128 then p29_e <= to_unsigned(128, 8) - unsigned(p28_d(7 downto 0));
            else p29_e <= (others => '0'); end if;
            -- 30: green x VCA; blue x 1.1875; red level; blue bias (+ edge fringe)
            p30_gp <= resize(p29_g8 * p29_vg, 13) + resize(p29_g8, 13);
            p30_b9b <= resize(p29_b9a, 12) + resize(shift_right(p29_b9a, 3), 12) + resize(shift_right(p29_b9a, 4), 12);
            p30_rh <= p29_rh;
            if l_clean = '1' then p30_bbe <= resize(p29_bb, 13);
            else p30_bbe <= resize(p29_bb, 13) + signed(shift_left(resize(p29_e, 13), 1)); end if;
            -- 31
            p31_g8 <= p30_gp(12 downto 5);
            p31_b9 <= resize(p30_b9b, 14) + resize(p30_bbe, 14);
            p31_rl <= unsigned(rseq);
            p31_rh <= p30_rh;
            -- 32: blue level (full in the key)
            -- red: sequence level + red noise / 2 (+16 in the mosaic)
            v_11 := signed(resize(p31_rl, 12)) + resize(p31_rh, 12);
            if p_key(31) = '1' then v_11 := v_11 + 16; end if;
            if v_11 < 0 then p32_r <= (others => '0');
            elsif v_11 > 255 then p32_r <= (others => '1');
            else p32_r <= unsigned(v_11(7 downto 0)); end if;
            p32_g <= p31_g8;
            if p_key(31) = '1' then p32_b <= (others => '1');
            elsif p31_b9 < 0 then p32_b <= (others => '0');
            elsif p31_b9 > 511 then p32_b <= (others => '1');
            else p32_b <= unsigned(p31_b9(8 downto 1)); end if;
            -- 33: ROM outputs (p_rom); 34: sums
            p34_ys <= resize(unsigned(rom_r(30 downto 20)), 12) + resize(unsigned(rom_g(30 downto 20)), 12)
                      + resize(unsigned(rom_b(30 downto 20)), 12);
            p34_us <= signed(resize(unsigned(rom_r(19 downto 10)), 12)) - signed(resize(unsigned(rom_g(19 downto 10)), 12))
                      - signed(resize(unsigned(rom_b(19 downto 10)), 12));
            p34_vs <= signed(resize(unsigned(rom_b(9 downto 0)), 12)) - signed(resize(unsigned(rom_r(9 downto 0)), 12))
                      - signed(resize(unsigned(rom_g(9 downto 0)), 12));
            -- 35: offsets; luma clamp (pre-boosted 16/13; the conditioning takes white to ~777).
            -- Chroma stays within 512 +- 223 by construction; neutral outside the active line.
            v_y := resize(p34_ys(11 downto 1), 12) + 64;
            if v_y > 940 then p35_y <= to_unsigned(940, 10); else p35_y <= v_y(9 downto 0); end if;
            v_11 := shift_right(p34_us, 1) + 512;
            if s_gav_sr(33) = '1' then p35_u <= unsigned(v_11(9 downto 0)); else p35_u <= to_unsigned(512, 10); end if;
            v_11 := shift_right(p34_vs, 1) + 512;
            if s_gav_sr(33) = '1' then p35_v <= unsigned(v_11(9 downto 0)); else p35_v <= to_unsigned(512, 10); end if;
            -- 36..39: the K5 palette (p_kpal) reads the stage-35 picture.  Since v0.7.0 the conditioning
            -- below runs 4 stages later than its signal names say (s_y36 = stage 40 .. s_y42 = stage 46).
            -- 40..45: output conditioning (chroma [1 2 2 2 2 2 2 2 1]/16 as two
            -- adjacent 8-sums, luma [1 2 1]; centre at stage 45)
            -- 8-sums from the chroma ring; re-anchored to 8 x neutral once the window is all blanking
            if s_gav_sr(38) = '0' and s_gav_sr(45) = '0' then
                s_boxu <= to_unsigned(4096, 14); s_boxv <= to_unsigned(4096, 14);
            else
                s_boxu <= s_boxu + kp_uo - unsigned(c_old(19 downto 10));
                s_boxv <= s_boxv + kp_vo - unsigned(c_old(9 downto 0));
            end if;
            s_boxud <= s_boxu; s_boxvd <= s_boxv;
            v_sc := resize(s_boxu, 15) + s_boxud; s_u41 <= v_sc(13 downto 4);
            v_sc := resize(s_boxv, 15) + s_boxvd; s_v41 <= v_sc(13 downto 4);
            s_y36 <= kp_yo; s_y37 <= s_y36; s_y38 <= s_y37; s_y39 <= s_y38;
            s_y40 <= s_y39; s_y41x <= s_y40;
            v_sy := resize(s_y39, 12) + shift_left(resize(s_y40, 12), 1) + resize(s_y41x, 12);
            s_yf41 <= v_sy(11 downto 2);
            -- 46: luma toward black (white 940 -> 777); blanking gate; output register (46-clock latency)
            if s_yf41 > 64 then v_dly := s_yf41 - 64; else v_dly := (others => '0'); end if;
            if s_gav_sr(44) = '1' then
                s_y42 <= s_yf41 - shift_right(v_dly, 3) - shift_right(v_dly, 4);
                s_u42 <= s_u41; s_v42 <= s_v41;
            else
                s_y42 <= to_unsigned(64, 10); s_u42 <= to_unsigned(512, 10); s_v42 <= to_unsigned(512, 10);
            end if;

            -- delays
            p_first(1) <= b_first;
            for i in 2 to 26 loop p_first(i) <= p_first(i - 1); end loop;
            for i in 12 to 32 loop p_key(i) <= p_key(i - 1); end loop;
            p_e18 <= unsigned(e_q(7 downto 0));   -- the edge ramp through its ring (6 clocks)
            p_rn20 <= signed(q_q(9 downto 0));     -- the red noise through its ring (4 clocks)
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- K5 Palette (v0.7.0, uniform Heirloom controls): steps 2..9 recolour the
    -- finished picture from C_KPAL (slot & warm & tone band); Photo and Plaid
    -- pass it through.  Four clocks in every mode (stages 36..39); black off the
    -- generated avid, so the output box still re-anchors in every blanking interval.
    ---------------------------------------------------------------------------
    p_kprom : process(clk)
    begin
        if rising_edge(clk) then
            kp_q <= C_KPAL(to_integer(kp_a));
        end if;
    end process p_kprom;

    p_kpal : process(clk)
        variable v_d : unsigned(9 downto 0);
        variable v_e : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            -- 36: address; band = 1.25 (Y - 64) / 32 (0 .. 31), warm = U >= 512
            if p35_y > 64 then v_d := p35_y - 64; else v_d := (others => '0'); end if;
            v_e := resize(v_d, 11) + resize(v_d(9 downto 2), 11);
            if v_e(10) = '1' then kp_a <= s_pali(2 downto 0) & p35_u(9) & "11111";
            else kp_a <= s_pali(2 downto 0) & p35_u(9) & v_e(9 downto 5); end if;
            kp_y1 <= p35_y; kp_u1 <= p35_u; kp_v1 <= p35_v;
            -- 37: table read (p_kprom); 38: fabric copy
            kp_y2 <= kp_y1; kp_u2 <= kp_u1; kp_v2 <= kp_v1;
            kp_f <= kp_q;
            kp_y3 <= kp_y2; kp_u3 <= kp_u2; kp_v3 <= kp_v2;
            -- 39: the step's colour or the picture; black off the generated avid
            if s_gav_sr(37) = '0' then
                kp_yo <= to_unsigned(64, 10); kp_uo <= to_unsigned(512, 10); kp_vo <= to_unsigned(512, 10);
            elsif s_kpon = '1' then
                kp_yo <= unsigned(kp_f(15 downto 10)) & "0000";
                kp_uo <= unsigned(kp_f(9 downto 5)) & "00000";
                kp_vo <= unsigned(kp_f(4 downto 0)) & "00000";
            else
                kp_yo <= kp_y3; kp_uo <= kp_u3; kp_vo <= kp_v3;
            end if;
        end if;
    end process p_kpal;

    s_io_align_in.y       <= std_logic_vector(s_y42);
    s_io_align_in.u       <= std_logic_vector(s_u42);
    s_io_align_in.v       <= std_logic_vector(s_v42);
    s_io_align_in.hsync_n <= s_out(3);
    s_io_align_in.vsync_n <= s_out(2);
    s_io_align_in.field_n <= s_out(1);
    s_io_align_in.avid    <= s_gav_sr(C_LAT - 1);

    -- IO-align pad: video and syncs delayed together, so only the total
    -- latency changes (46 -> 48).
    p_io_align_pad : process(clk)
    begin
        if rising_edge(clk) then
            s_io_align_pad(0) <= s_io_align_in;
            for i in 1 to 1 loop
                s_io_align_pad(i) <= s_io_align_pad(i - 1);
            end loop;
        end if;
    end process p_io_align_pad;

    data_out <= s_io_align_pad(1);

end architecture streak;
