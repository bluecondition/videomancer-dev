-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Reeded
-- Author:              czartroniks
--
-- The camera behind reeded glass. The screen is a row of long narrow lenses
-- (flutes). Every flute shows its own slice of the picture: squeezed when the
-- subject is near the glass, a single streak of colour at the focus, and a
-- whole mirrored view when the subject stands far back. Red and blue bend by
-- slightly different amounts, so edges carry a colour fringe.
--
-- Engine:
--   picture  the line is kept in three short rings (512 pixels): luma with
--            the step to the next pixel, luma again for the fringe, chroma.
--            The output runs 256 pixels behind the input, so a flute can read
--            up to 240 pixels to either side of itself on the SAME line
--   flutes   a phase counts across the line (2^20 a flute); its start on
--            each line carries the tilt, the slide and the wander
--   bend     a 256-entry table refilled every field: for each place across
--            a flute, how far sideways to read (eighths of a pixel), a second
--            distance for the fringe, and the flute's own shading
--   fringe   the second luma read minus the first, laid on as red / blue
--   output   [1 2 1] on Y, U and V (edges replicated), blanked outside a
--            generated avid (parity-locked start, fixed width)
--
-- Latency: 272 clocks in every mode. processing_delay_clks = 272.
--
-- Register map:
--   registers_in(0)    K1 Flutes   20 .. 120 flutes across the screen
--   registers_in(1)    K2 Tilt     the glass turned up to 45 degrees either way
--   registers_in(2)    K3 Fringe   colour split
--   registers_in(3)    K4 Wave     hand-made glass: the flutes wander
--   registers_in(4)    K5 Slide    the glass slides sideways, still at centre
--   registers_in(5)    K6 Video    camera strength (contrast and colour)
--   registers_in(6)(0) S7  Glass   Round / Prism
--   registers_in(6)(1) S8  Pane    Glass / Clear Strip
--   registers_in(6)(2) S9  Finish  Polished / Frosted
--   registers_in(6)(3) S10 Light   Ribbed / Flat
--   registers_in(6)(4) S11 Source  Video / Osc
--   registers_in(7)    P12 Distance  how far behind the glass the subject is
--   registers_in(8)    timing ID (3 downto 0)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture reeded of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 272;
    constant C_N_R : natural := 250;   -- ring delay, input side (t6) to output side (r0)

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

    -- a glide: g += (k - g) / 8, g in eighths of a count
    function f_glide(k : unsigned(9 downto 0); g : unsigned(12 downto 0)) return unsigned is
        variable d : signed(13 downto 0);
        variable s : signed(13 downto 0);
    begin
        d := signed('0' & k & "000") - signed('0' & g);
        s := signed('0' & g) + shift_right(d, 3);
        return unsigned(s(12 downto 0));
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

    function f_clamp10(v : signed) return unsigned is
    begin
        if v < 0 then
            return to_unsigned(0, 10);
        elsif v > 1023 then
            return to_unsigned(1023, 10);
        else
            return unsigned(v(9 downto 0));
        end if;
    end function;

    ---------------------------------------------------------------------------
    -- Tables (.combo12_work: reeded_tables.txt)
    --   C_INC  phase per virtual pixel (2^20 a flute), 96 .. 16 pixels a flute
    --   C_HP   half a flute in eighths of a virtual pixel
    --   C_ROM  bend of a round flute (signed, 64 = half a flute) & its shading (128 = 1)
    ---------------------------------------------------------------------------
    type t_inc is array (0 to 63) of natural range 0 to 131071;
    constant C_INC : t_inc := (
        10923, 11238, 11562, 11896, 12239, 12592, 12955, 13329,
        13713, 14109, 14516, 14935, 15366, 15809, 16265, 16734,
        17217, 17714, 18225, 18750, 19291, 19848, 20420, 21009,
        21616, 22239, 22881, 23541, 24220, 24919, 25638, 26377,
        27138, 27921, 28727, 29555, 30408, 31285, 32188, 33116,
        34072, 35055, 36066, 37106, 38177, 39278, 40411, 41577,
        42777, 44011, 45280, 46587, 47931, 49313, 50736, 52200,
        53705, 55255, 56849, 58489, 60176, 61912, 63698, 65536);
    type t_hp is array (0 to 63) of natural range 0 to 511;
    constant C_HP : t_hp := (
        384, 373, 363, 353, 343, 333, 324, 315, 306, 297, 289, 281, 273, 265, 258, 251,
        244, 237, 230, 224, 217, 211, 205, 200, 194, 189, 183, 178, 173, 168, 164, 159,
        155, 150, 146, 142, 138, 134, 130, 127, 123, 120, 116, 113, 110, 107, 104, 101,
        98, 95, 93, 90, 88, 85, 83, 80, 78, 76, 74, 72, 70, 68, 66, 64);
    type t_rom is array (0 to 255) of natural range 0 to 65535;
    constant C_ROM : t_rom := (
        45914, 46170, 46427, 46684, 46685, 46942, 47199, 47456,
        47456, 47713, 47970, 48227, 48483, 48484, 48741, 48998,
        48998, 49255, 49512, 49768, 49769, 50026, 50282, 50283,
        50540, 50796, 51053, 51054, 51310, 51567, 51568, 51825,
        52082, 52083, 52340, 52597, 52598, 52855, 53112, 53114,
        53371, 53629, 53631, 53888, 53890, 54148, 54406, 54408,
        54666, 54924, 54926, 55183, 55185, 55442, 55699, 55700,
        55957, 55958, 56214, 56470, 56470, 56725, 56724, 56980,
        57235, 57233, 57488, 57487, 57741, 57740, 57995, 58249,
        58248, 58503, 58502, 58757, 58756, 59011, 59010, 59266,
        59265, 59521, 59776, 59776, 60032, 60032, 60288, 60287,
        60543, 60543, 60799, 60799, 61055, 61055, 61311, 61311,
        61567, 61824, 61824, 62080, 62080, 62336, 62336, 62592,
        62592, 62848, 62848, 63104, 63104, 63360, 63360, 63616,
        63616, 63872, 63872, 64128, 64128, 64384, 64384, 64640,
        64640, 64896, 64896, 65152, 65152, 65408, 65408, 128,
        128, 384, 384, 640, 640, 896, 896, 1152,
        1152, 1408, 1408, 1664, 1664, 1920, 1920, 2176,
        2176, 2432, 2432, 2688, 2688, 2944, 2944, 3200,
        3200, 3456, 3456, 3712, 3712, 3968, 3967, 4223,
        4479, 4479, 4735, 4735, 4991, 4991, 5247, 5247,
        5503, 5503, 5759, 5758, 6014, 6014, 6270, 6526,
        6526, 6782, 6782, 7037, 7037, 7293, 7293, 7549,
        7549, 7804, 8060, 8060, 8316, 8316, 8571, 8571,
        8827, 9083, 9083, 9338, 9338, 9594, 9850, 9849,
        10105, 10105, 10360, 10616, 10616, 10871, 10871, 11127,
        11382, 11382, 11638, 11893, 11893, 12148, 12148, 12404,
        12659, 12659, 12914, 13170, 13169, 13425, 13680, 13680,
        13935, 14191, 14190, 14446, 14701, 14701, 14956, 15211,
        15467, 15466, 15722, 15977, 15976, 16232, 16487, 16742,
        16742, 16997, 17252, 17251, 17507, 17762, 18017, 18272,
        18272, 18527, 18782, 19037, 19036, 19291, 19546, 19802);

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r16 is array (0 to 511) of std_logic_vector(15 downto 0);
    type t_r8  is array (0 to 511) of std_logic_vector(7 downto 0);
    type t_r4  is array (0 to 511) of std_logic_vector(3 downto 0);
    type t_lut is array (0 to 255) of std_logic_vector(31 downto 0);

    signal r_ya  : t_r16 := (others => (others => '0'));   -- luma & step to the next pixel
    signal r_yb  : t_r8  := (others => (others => '0'));   -- luma (fringe read)
    signal r_uv  : t_r16 := (others => (others => '0'));   -- chroma (U & V, 8 bits each)
    signal r_rs  : t_r4  := (others => (others => '0'));   -- avid and syncs
    signal r_lut : t_lut := (others => (others => '0'));   -- bend table

    signal s_qya : std_logic_vector(15 downto 0) := (others => '0');
    signal s_qyb : std_logic_vector(7 downto 0)  := (others => '0');
    signal s_quv : std_logic_vector(15 downto 0) := (others => '0');
    signal s_rq  : std_logic_vector(3 downto 0)  := (others => '0');
    signal s_lq  : std_logic_vector(31 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_ya  : signal is true;
    attribute no_rw_check of r_yb  : signal is true;
    attribute no_rw_check of r_uv  : signal is true;
    attribute no_rw_check of r_rs  : signal is true;
    attribute no_rw_check of r_lut : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid     : std_logic_vector(3 downto 0) := (others => '0');
    signal s_xc      : unsigned(1 downto 0) := (others => '0');          -- 0 = 1080, 1 = 720, 2 = SD
    signal s_vstep_x : unsigned(2 downto 0) := "010";
    signal s_vstep_y : unsigned(11 downto 0) := (others => '0');
    signal s_wm1     : unsigned(10 downto 0) := to_unsigned(1919, 11);   -- active width - 1
    signal s_px1, s_px2 : unsigned(10 downto 0) := (others => '0');      -- the clear strip
    signal s_fstep   : unsigned(3 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Generated avid (parity-locked start, fixed-width end): aurora / cubist
    ---------------------------------------------------------------------------
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt  : unsigned(10 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Input side ("tN" = N clocks after data_in; g_avid is t4)
    ---------------------------------------------------------------------------
    signal s1_y, s1_u, s1_v : unsigned(9 downto 0) := (others => '0');
    signal s2_y, s2_u, s2_v : unsigned(9 downto 0) := (others => '0');
    signal s3_yl, s3_yh, s3_ul, s3_uh, s3_vl, s3_vh : signed(13 downto 0) := (others => '0');
    signal s4_y, s4_u, s4_v : unsigned(9 downto 0) := (others => '0');
    signal s5_y8, s5_u8, s5_v8 : unsigned(7 downto 0) := (others => '0');
    signal s6_y8, s6_u8, s6_v8 : unsigned(7 downto 0) := (others => '0');
    signal s6_d  : signed(7 downto 0) := (others => '0');
    type t_sy is array (natural range <>) of std_logic_vector(2 downto 0);
    signal s_sy   : t_sy(1 to 6) := (others => (others => '0'));
    signal s_av   : std_logic_vector(3 downto 1) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';
    signal s_vx   : unsigned(12 downto 0) := (others => '0');
    signal s_vy   : unsigned(18 downto 0) := (others => '0');
    signal s_o1, s_o2 : unsigned(11 downto 0) := (others => '0');
    signal s_wp   : unsigned(8 downto 0) := (others => '0');
    signal s_a0w  : unsigned(8 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Output side ("rN" = N clocks after the ring's avid register)
    ---------------------------------------------------------------------------
    signal s_avr  : std_logic_vector(13 downto 0) := (others => '0');
    signal s_sr   : t_sy(0 to 13) := (others => (others => '0'));
    signal s_ph   : unsigned(19 downto 0) := (others => '0');
    signal s_xo   : unsigned(10 downto 0) := (others => '0');
    signal s_a0r  : unsigned(8 downto 0) := (others => '0');
    signal s_x1   : unsigned(10 downto 0) := (others => '0');
    signal s_pn1  : std_logic := '0';
    signal s_lf   : unsigned(15 downto 0) := x"ACE1";
    signal s2_d1, s2_d2 : signed(11 downto 0) := (others => '0');
    signal s2_xj  : signed(12 downto 0) := (others => '0');
    signal s3_s1, s3_s2 : signed(12 downto 0) := (others => '0');
    signal s3_f, s4_f, s5_f, s6_f : unsigned(2 downto 0) := (others => '0');
    signal s_ra1, s_ra2 : unsigned(8 downto 0) := (others => '0');
    type t_sh is array (natural range <>) of unsigned(7 downto 0);
    signal s_sh   : t_sh(2 to 9) := (others => to_unsigned(128, 8));
    signal s6_y, s6_yb, s6_u, s6_v : unsigned(7 downto 0) := (others => '0');
    signal s6_dd  : signed(7 downto 0) := (others => '0');
    signal s7_y   : unsigned(9 downto 0) := (others => '0');
    signal s7_dl  : signed(8 downto 0) := (others => '0');
    signal s7_u, s7_v : unsigned(7 downto 0) := (others => '0');
    signal s8_e, s8_u, s8_v : signed(12 downto 0) := (others => '0');
    signal s9_e, s9_u, s9_v : unsigned(9 downto 0) := (others => '0');
    signal s10_ml, s10_mh : signed(14 downto 0) := (others => '0');
    signal s10_u, s10_v : unsigned(9 downto 0) := (others => '0');
    signal s11_y, s11_u, s11_v : unsigned(9 downto 0) := (others => '0');
    signal s12_y, s12_u, s12_v : unsigned(9 downto 0) := (others => '0');
    signal s13_y, s13_u, s13_v : unsigned(9 downto 0) := (others => '0');
    signal s13_py, s13_pu, s13_pv : unsigned(9 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Controls, the field and line sequencer, the table fill
    ---------------------------------------------------------------------------
    signal s_cv   : std_logic := '0';
    signal s_nf   : unsigned(3 downto 0) := (others => '0');
    signal s_h1, s_h3, s_h6 : unsigned(9 downto 0) := (others => '0');
    signal s_g2, s_g4, s_g12 : unsigned(12 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_gain : unsigned(5 downto 0) := to_unsigned(32, 6);
    signal s_spl  : unsigned(3 downto 0) := (others => '0');
    signal s_spd  : signed(13 downto 0) := (others => '0');
    signal s_tmag : unsigned(7 downto 0) := (others => '0');
    signal s_tneg : std_logic := '0';
    signal s_fcq  : unsigned(11 downto 0) := (others => '0');

    signal s_st   : unsigned(4 downto 0) := (others => '0');
    signal s_incv : unsigned(16 downto 0) := (others => '0');
    signal s_hpv  : unsigned(8 downto 0) := (others => '0');
    signal s_incn, s_inc : unsigned(17 downto 0) := (others => '0');
    signal s_hp   : unsigned(8 downto 0) := (others => '0');
    signal s_tl, s_th : signed(21 downto 0) := (others => '0');
    signal s_kl, s_kh : signed(13 downto 0) := (others => '0');
    signal s_tst  : signed(19 downto 0) := (others => '0');
    signal s_ta   : signed(19 downto 0) := (others => '0');
    signal s_kd0  : unsigned(8 downto 0) := (others => '0');
    signal s_kd   : unsigned(9 downto 0) := (others => '0');
    signal s_phr, s_phs, s_phw, s_pht, s_ph0 : unsigned(19 downto 0) := (others => '0');
    signal s_vyl  : unsigned(18 downto 0) := (others => '0');
    signal s_n    : unsigned(3 downto 0) := (others => '0');
    signal s_cn   : unsigned(3 downto 0) := (others => '0');
    signal s_x1o, s_v1o, s_x2o, s_v2o : signed(15 downto 0) := (others => '0');
    signal s_ws   : signed(10 downto 0) := (others => '0');
    signal s_wl, s_wh : signed(14 downto 0) := (others => '0');
    signal s_lgo  : std_logic := '0';

    signal s_li   : unsigned(7 downto 0) := (others => '0');
    signal s_lrun : std_logic := '0';
    signal s_lv   : std_logic_vector(5 downto 0) := (others => '0');
    signal s_romq : unsigned(15 downto 0) := (others => '0');
    signal s_i0   : std_logic := '0';
    signal s_fg   : signed(7 downto 0) := (others => '0');
    signal s_fsh  : t_sh(1 to 4) := (others => to_unsigned(128, 8));
    signal s_fpl, s_fph : signed(12 downto 0) := (others => '0');
    signal s_fd1, s_fd1b : signed(11 downto 0) := (others => '0');
    signal s_ffl  : signed(15 downto 0) := (others => '0');
    signal s_lwe  : std_logic := '0';
    signal s_lwa  : unsigned(7 downto 0) := (others => '0');
    signal s_lwd  : std_logic_vector(31 downto 0) := (others => '0');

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
                    s_xc <= "10"; s_vstep_x <= "100"; s_wm1 <= to_unsigned(719, 11);
                    s_px1 <= to_unsigned(240, 11); s_px2 <= to_unsigned(480, 11);
                when 5 | 6 | 14 =>
                    s_xc <= "01"; s_vstep_x <= "011"; s_wm1 <= to_unsigned(1279, 11);
                    s_px1 <= to_unsigned(427, 11); s_px2 <= to_unsigned(853, 11);
                when others =>
                    s_xc <= "00"; s_vstep_x <= "010"; s_wm1 <= to_unsigned(1919, 11);
                    s_px1 <= to_unsigned(640, 11); s_px2 <= to_unsigned(1280, 11);
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 2 | 4 | 6 | 10 | 14 => s_fstep <= "0100";   -- 60 fields
                when 1 | 5 | 8 | 12          => s_fstep <= "0101";   -- 50
                when 11                      => s_fstep <= "1010";   -- 25
                when 3 | 9                   => s_fstep <= "1010";   -- 24
                when others                  => s_fstep <= "1000";   -- 30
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
    -- Input side: latch, field detect, Osc source, camera strength, the
    -- ring word (the last pixel of the line is held through blanking)
    ---------------------------------------------------------------------------
    p_in : process(clk)
        variable v_ls : std_logic;
        variable v_xp, v_yi, v_u1, v_u2 : unsigned(11 downto 0);
        variable v_t1, v_t4, v_t5 : unsigned(7 downto 0);
        variable v_t2 : unsigned(6 downto 0);
        variable v_e  : signed(10 downto 0);
        variable v_q  : signed(17 downto 0);
        variable v_r  : signed(11 downto 0);
        variable v_d  : signed(8 downto 0);
    begin
        if rising_edge(clk) then
            -- t1: input latch (U/V swapped here and again at the output)
            s1_y  <= unsigned(data_in.y);
            s1_u  <= unsigned(data_in.v);
            s1_v  <= unsigned(data_in.u);
            s_sy(1) <= data_in.field_n & data_in.vsync_n & data_in.hsync_n;
            for i in 2 to 6 loop
                s_sy(i) <= s_sy(i - 1);
            end loop;
            s_av(1) <= g_avid;
            s_av(2) <= s_av(1);
            s_av(3) <= s_av(2);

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
            s_o1 <= v_yi + resize(s_fcq(11 downto 2), 12);
            s_o2 <= v_yi - resize(s_fcq(11 downto 1), 12);

            -- t2: the source. Osc = two sets of slow diagonal bands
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

            -- t3, t4: camera strength, (x - 512) * gain / 32 + 512
            v_e := signed('0' & s2_y) - 512;
            s3_yl <= f_mul(v_e, s_gain(2 downto 0));
            s3_yh <= f_mul(v_e, s_gain(5 downto 3));
            v_e := signed('0' & s2_u) - 512;
            s3_ul <= f_mul(v_e, s_gain(2 downto 0));
            s3_uh <= f_mul(v_e, s_gain(5 downto 3));
            v_e := signed('0' & s2_v) - 512;
            s3_vl <= f_mul(v_e, s_gain(2 downto 0));
            s3_vh <= f_mul(v_e, s_gain(5 downto 3));

            v_q  := resize(s3_yl, 18) + shift_left(resize(s3_yh, 18), 3);
            v_r  := resize(shift_right(v_q, 5), 12) + 512;
            s4_y <= unsigned(v_r(9 downto 0));
            v_q  := resize(s3_ul, 18) + shift_left(resize(s3_uh, 18), 3);
            v_r  := resize(shift_right(v_q, 5), 12) + 512;
            s4_u <= unsigned(v_r(9 downto 0));
            v_q  := resize(s3_vl, 18) + shift_left(resize(s3_vh, 18), 3);
            v_r  := resize(shift_right(v_q, 5), 12) + 512;
            s4_v <= unsigned(v_r(9 downto 0));

            -- t5: 8 bits
            s5_y8 <= s4_y(9 downto 2);
            s5_u8 <= s4_u(9 downto 2);
            s5_v8 <= s4_v(9 downto 2);

            -- t6: the ring word. d = next pixel - this one; outside the line the last pixel is held
            v_d := signed('0' & s4_y(9 downto 2)) - signed('0' & s5_y8);
            if s_av(1) = '1' then
                s6_y8 <= s5_y8;
                s6_u8 <= s5_u8;
                s6_v8 <= s5_v8;
                if g_avid = '0' then
                    s6_d <= (others => '0');
                elsif v_d > 127 then
                    s6_d <= to_signed(127, 8);
                elsif v_d < -127 then
                    s6_d <= to_signed(-127, 8);
                else
                    s6_d <= v_d(7 downto 0);
                end if;
            else
                s6_d <= (others => '0');
            end if;
            if s_av(2) = '1' and s_av(3) = '0' then
                s_a0w <= s_wp;         -- where pixel 0 of this line is being written
            end if;
            s_wp <= s_wp + 1;
        end if;
    end process;

    p_rya : process(clk)
    begin
        if rising_edge(clk) then
            r_ya(to_integer(s_wp)) <= std_logic_vector(s6_y8) & std_logic_vector(s6_d);
            s_qya <= r_ya(to_integer(s_ra1));
        end if;
    end process;

    p_ryb : process(clk)
    begin
        if rising_edge(clk) then
            r_yb(to_integer(s_wp)) <= std_logic_vector(s6_y8);
            s_qyb <= r_yb(to_integer(s_ra2));
        end if;
    end process;

    p_ruv : process(clk)
    begin
        if rising_edge(clk) then
            r_uv(to_integer(s_wp)) <= std_logic_vector(s6_u8) & std_logic_vector(s6_v8);
            s_quv <= r_uv(to_integer(s_ra1));
        end if;
    end process;

    p_rrs : process(clk)
    begin
        if rising_edge(clk) then
            r_rs(to_integer(s_wp)) <= s_av(2) & s_sy(6);
            s_rq <= r_rs(to_integer(s_wp - C_N_R));
        end if;
    end process;

    p_rlut : process(clk)
    begin
        if rising_edge(clk) then
            if s_lwe = '1' then
                r_lut(to_integer(s_lwa)) <= s_lwd;
            end if;
            s_lq <= r_lut(to_integer(s_ph(19 downto 12)));     -- r1
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Output side
    ---------------------------------------------------------------------------
    p_rd : process(clk)
        variable v_j   : signed(3 downto 0);
        variable v_jj  : signed(4 downto 0);
        variable v_a   : unsigned(8 downto 0);
        variable v_df  : signed(10 downto 0);
        variable v_y   : signed(11 downto 0);
        variable v_fr  : signed(12 downto 0);
        variable v_m   : signed(19 downto 0);
        variable v_o   : signed(13 downto 0);
        variable v_nx, v_pv : unsigned(9 downto 0);
        variable v_s   : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- r0: the flute phase and the pixel number
            s_avr <= s_avr(12 downto 0) & s_rq(3);
            s_sr(0) <= s_rq(2 downto 0);
            for i in 1 to 13 loop
                s_sr(i) <= s_sr(i - 1);
            end loop;
            if s_rq(3) = '1' then
                if s_avr(0) = '0' then
                    s_ph  <= s_ph0;
                    s_xo  <= (others => '0');
                    s_a0r <= s_a0w;
                else
                    s_ph <= s_ph + resize(s_inc, 20);
                    s_xo <= s_xo + 1;
                end if;
            end if;
            s_lf <= s_lf(14 downto 0) & (s_lf(15) xor s_lf(13) xor s_lf(12) xor s_lf(10));

            -- r1 (table read in p_rlut): clear strip
            s_x1  <= s_xo;
            s_pn1 <= '0';
            if s_sw(1) = '1' and s_xo >= s_px1 and s_xo < s_px2 then
                s_pn1 <= '1';
            end if;

            -- r2: the table word; frosted glass shakes the read place
            if s_pn1 = '1' then
                s2_d1   <= (others => '0');
                s2_d2   <= (others => '0');
                s_sh(2) <= to_unsigned(128, 8);
            else
                s2_d1   <= signed(s_lq(11 downto 0));
                s2_d2   <= signed(s_lq(23 downto 12));
                s_sh(2) <= unsigned(s_lq(31 downto 24));
            end if;
            v_j := s_lf(14) & s_lf(9) & s_lf(5) & s_lf(0);
            case s_xc is
                when "00"   => v_jj := resize(v_j, 5);
                when "01"   => v_jj := resize(v_j, 5) - resize(shift_right(v_j, 2), 5);
                when others => v_jj := resize(shift_right(v_j, 1), 5);
            end case;
            if s_sw(2) = '0' or s_pn1 = '1' then
                v_jj := (others => '0');
            end if;
            s2_xj <= signed(unsigned'("00" & s_x1)) + resize(v_jj, 13);
            for i in 3 to 9 loop
                s_sh(i) <= s_sh(i - 1);
            end loop;

            -- r3: read places (pixel number + whole pixels of the bend)
            s3_s1 <= s2_xj + resize(s2_d1(11 downto 3), 13);
            s3_s2 <= s2_xj + resize(s2_d2(11 downto 3), 13);
            s3_f  <= unsigned(s2_d1(2 downto 0));

            -- r4: ring addresses (left of the line: its first pixel)
            if s3_s1(12) = '1' then v_a := (others => '0'); else v_a := unsigned(s3_s1(8 downto 0)); end if;
            s_ra1 <= s_a0r + v_a;
            if s3_s2(12) = '1' then v_a := (others => '0'); else v_a := unsigned(s3_s2(8 downto 0)); end if;
            s_ra2 <= s_a0r + v_a;
            s4_f  <= s3_f;
            s5_f  <= s4_f;

            -- r6: the ring words
            s6_y  <= unsigned(s_qya(15 downto 8));
            s6_dd <= signed(s_qya(7 downto 0));
            s6_yb <= unsigned(s_qyb);
            s6_u  <= unsigned(s_quv(15 downto 8));
            s6_v  <= unsigned(s_quv(7 downto 0));
            s6_f  <= s5_f;

            -- r7: luma between two pixels; the fringe difference
            v_df  := f_mul(s6_dd, s6_f);
            v_y   := signed(unsigned'("00" & s6_y & "00")) + resize(shift_right(v_df, 1), 12);
            s7_y  <= unsigned(v_y(9 downto 0));
            s7_dl <= signed('0' & s6_yb) - signed('0' & s6_y);
            s7_u  <= s6_u;
            s7_v  <= s6_v;

            -- r8: fringe as red / blue: Y + d/8, U - 5d/8, V + 5d/8 (d on the 10-bit scale = 4 dl)
            v_fr := resize(shift_left(resize(s7_dl, 12), 1), 13) + resize(shift_right(s7_dl, 1), 13);
            s8_e <= signed(unsigned'("000" & s7_y)) - 64 + resize(shift_right(s7_dl, 1), 13);
            s8_u <= signed(unsigned'("000" & s7_u & "00")) - v_fr;
            s8_v <= signed(unsigned'("000" & s7_v & "00")) + v_fr;

            -- r9: clamps
            s9_e <= f_clamp10(s8_e);
            s9_u <= f_clamp10(s8_u);
            s9_v <= f_clamp10(s8_v);

            -- r10, r11: the flute's shading on luma above black
            s10_ml <= f_mul(signed('0' & s9_e), s_sh(9)(3 downto 0));
            s10_mh <= f_mul(signed('0' & s9_e), s_sh(9)(7 downto 4));
            s10_u  <= s9_u;
            s10_v  <= s9_v;
            v_m := resize(s10_ml, 20) + shift_left(resize(s10_mh, 20), 4);
            v_o := resize(shift_right(v_m, 7), 14) + 64;
            if v_o > 940 then
                s11_y <= to_unsigned(940, 10);
            else
                s11_y <= unsigned(v_o(9 downto 0));
            end if;
            s11_u <= s10_u;
            s11_v <= s10_v;

            -- r13: [1 2 1] / 4 on Y, U and V, the line's end pixels repeated
            s12_y <= s11_y; s12_u <= s11_u; s12_v <= s11_v;
            s13_py <= s12_y; s13_pu <= s12_u; s13_pv <= s12_v;
            if s_avr(11) = '1' then v_nx := s11_y; else v_nx := s12_y; end if;
            if s_avr(13) = '1' then v_pv := s13_py; else v_pv := s12_y; end if;
            v_s := resize(v_nx, 12) + resize(s12_y & '0', 12) + resize(v_pv, 12) + 2;
            s13_y <= v_s(11 downto 2);
            if s_avr(11) = '1' then v_nx := s11_u; else v_nx := s12_u; end if;
            if s_avr(13) = '1' then v_pv := s13_pu; else v_pv := s12_u; end if;
            v_s := resize(v_nx, 12) + resize(s12_u & '0', 12) + resize(v_pv, 12) + 2;
            s13_u <= v_s(11 downto 2);
            if s_avr(11) = '1' then v_nx := s11_v; else v_nx := s12_v; end if;
            if s_avr(13) = '1' then v_pv := s13_pv; else v_pv := s12_v; end if;
            v_s := resize(v_nx, 12) + resize(s12_v & '0', 12) + resize(v_pv, 12) + 2;
            s13_v <= v_s(11 downto 2);

            -- r14: gate
            if s_avr(13) = '1' then
                s_out.y <= std_logic_vector(s13_y);
                s_out.u <= std_logic_vector(s13_v);
                s_out.v <= std_logic_vector(s13_u);
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= s_avr(13);
            s_out.field_n <= s_sr(13)(2);
            s_out.vsync_n <= s_sr(13)(1);
            s_out.hsync_n <= s_sr(13)(0);
        end if;
    end process;

    data_out <= s_out;

    ---------------------------------------------------------------------------
    -- Bend table fill: 256 entries through a short pipeline
    --   d1 = -(bend x Kd) / 64   eighths of a pixel, Kd = half flute x Distance
    --   d2 = d1 (1 + Fringe / 32) + Fringe / 2 pixels
    ---------------------------------------------------------------------------
    p_fill : process(clk)
        variable v_p  : signed(18 downto 0);
        variable v_d2 : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            if s_lgo = '1' then
                s_li   <= (others => '0');
                s_lrun <= '1';
            elsif s_lrun = '1' then
                if s_li = 255 then
                    s_lrun <= '0';
                end if;
                s_li <= s_li + 1;
            end if;
            s_lv <= s_lv(4 downto 0) & s_lrun;

            -- f0
            s_romq <= to_unsigned(C_ROM(to_integer(s_li)), 16);
            s_i0   <= s_li(7);
            -- f1: the flute's shape and shading
            if s_sw(0) = '0' then
                s_fg <= signed(s_romq(15 downto 8));
            elsif s_i0 = '0' then
                s_fg <= to_signed(-32, 8);
            else
                s_fg <= to_signed(32, 8);
            end if;
            if s_sw(3) = '1' then
                s_fsh(1) <= to_unsigned(128, 8);
            elsif s_sw(0) = '0' then
                s_fsh(1) <= s_romq(7 downto 0);
            elsif s_i0 = '0' then
                s_fsh(1) <= to_unsigned(150, 8);
            else
                s_fsh(1) <= to_unsigned(104, 8);
            end if;
            for i in 2 to 4 loop
                s_fsh(i) <= s_fsh(i - 1);
            end loop;
            -- f2
            s_fpl <= f_mul(s_fg, s_kd(4 downto 0));
            s_fph <= f_mul(s_fg, s_kd(9 downto 5));
            -- f3
            v_p   := resize(s_fpl, 19) + shift_left(resize(s_fph, 19), 5);
            s_fd1 <= resize(-shift_right(v_p, 6), 12);
            -- f4
            s_ffl  <= f_mul(s_fd1, s_spl);
            s_fd1b <= s_fd1;
            -- f5
            v_d2 := resize(s_fd1b, 14) + resize(shift_right(s_ffl, 5), 14) + signed(resize(s_spl & "00", 14));
            if v_d2 > 2040 then
                v_d2 := to_signed(2040, 14);
            elsif v_d2 < -2040 then
                v_d2 := to_signed(-2040, 14);
            end if;
            s_lwd <= std_logic_vector(s_fsh(4)) & std_logic_vector(v_d2(11 downto 0)) & std_logic_vector(s_fd1b);
            s_lwe <= s_lv(4);
            if s_lgo = '1' then
                s_lwa <= (others => '1');
            elsif s_lv(4) = '1' then
                s_lwa <= s_lwa + 1;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Sequencer. Every field (when vertical blanking is found): knobs, flute
    -- size, tilt step, Distance, slide, then the table fill. Every line (at
    -- the end of the output line): tilt and wander for the next line's start.
    ---------------------------------------------------------------------------
    p_seq : process(clk)
        variable v_k   : unsigned(9 downto 0);
        variable v_mag : unsigned(8 downto 0);
        variable v_m9  : unsigned(8 downto 0);
        variable v_t   : signed(25 downto 0);
        variable v_kk  : signed(17 downto 0);
        variable v_vy  : unsigned(18 downto 0);
        variable v_x1, v_v1, v_x2, v_v2 : signed(15 downto 0);
        variable v_w   : signed(19 downto 0);
        variable v_ws  : signed(16 downto 0);
    begin
        if rising_edge(clk) then
            s_lgo <= '0';

            if s_fld = '1' then
                -- knobs. Flutes, Fringe and Video hold inside +-3 counts (they follow freely for the
                -- first 15 fields); Tilt, Wave and Distance glide an eighth of the way a field
                v_k := unsigned(registers_in(0));
                if s_nf /= 15 or f_move(v_k, s_h1) then s_h1 <= v_k; end if;
                v_k := unsigned(registers_in(2));
                if s_nf /= 15 or f_move(v_k, s_h3) then s_h3 <= v_k; end if;
                v_k := unsigned(registers_in(5));
                if s_nf /= 15 or f_move(v_k, s_h6) then s_h6 <= v_k; end if;
                if s_nf /= 15 then s_nf <= s_nf + 1; end if;
                if s_cv = '0' then
                    s_g2  <= unsigned(registers_in(1)) & "000";
                    s_g4  <= unsigned(registers_in(3)) & "000";
                    s_g12 <= unsigned(registers_in(7)) & "000";
                else
                    s_g2  <= f_glide(unsigned(registers_in(1)), s_g2);
                    s_g4  <= f_glide(unsigned(registers_in(3)), s_g4);
                    s_g12 <= f_glide(unsigned(registers_in(7)), s_g12);
                end if;
                s_cv  <= '1';
                s_sw  <= registers_in(6)(4 downto 0);
                -- Slide: still inside +-20 of centre, then up to about 1.8 flutes a second
                v_k := unsigned(registers_in(4));
                if v_k(9) = '1' then v_mag := v_k(8 downto 0); else v_mag := not v_k(8 downto 0); end if;
                if v_mag < 20 then
                    s_spd <= (others => '0');
                else
                    v_m9 := v_mag - 20;
                    if v_k(9) = '1' then
                        s_spd <= signed(unsigned'('0' & v_m9 & "0000"));
                    else
                        s_spd <= -signed(unsigned'('0' & v_m9 & "0000"));
                    end if;
                end if;
                s_fcq <= s_fcq + resize(s_fstep, 12);
                s_st  <= to_unsigned(1, 5);
            else
                case to_integer(s_st) is
                    when 1 =>
                        -- flute size; Tilt as sign and size (still inside +-12 of centre)
                        s_incv <= to_unsigned(C_INC(to_integer(s_h1(9 downto 4))), 17);
                        s_hpv  <= to_unsigned(C_HP(to_integer(s_h1(9 downto 4))), 9);
                        s_spl  <= s_h3(9 downto 6);
                        s_gain <= resize(s_h6(9 downto 5), 6) + resize(s_h6(9 downto 9), 6);
                        if s_g2(12) = '1' then v_mag := s_g2(11 downto 3); else v_mag := not s_g2(11 downto 3); end if;
                        s_tneg <= not s_g2(12);
                        if v_mag < 12 then
                            s_tmag <= (others => '0');
                        else
                            v_m9 := v_mag - 12;
                            s_tmag <= v_m9(8 downto 1);
                        end if;
                        s_st <= to_unsigned(2, 5);
                    when 2 =>
                        -- to real pixels: x 1, x 1.5, x 2 (the half flute / 1, / 1.5, / 2)
                        case s_xc is
                            when "00" =>
                                s_incn <= resize(s_incv, 18);
                                s_hp   <= s_hpv;
                            when "01" =>
                                s_incn <= resize(s_incv, 18) + resize(s_incv(16 downto 1), 18);
                                s_hp   <= resize(s_hpv(8 downto 1), 9) + resize(s_hpv(8 downto 3), 9)
                                          + resize(s_hpv(8 downto 5), 9) + resize(s_hpv(8 downto 7), 9);
                            when others =>
                                s_incn <= s_incv & '0';
                                s_hp   <= resize(s_hpv(8 downto 1), 9);
                        end case;
                        s_st <= to_unsigned(3, 5);
                    when 3 =>
                        s_tl <= f_mul(signed('0' & s_incv), s_tmag(3 downto 0));
                        s_th <= f_mul(signed('0' & s_incv), s_tmag(7 downto 4));
                        s_kl <= f_mul(signed('0' & s_hp), s_g12(8 downto 5));
                        s_kh <= f_mul(signed('0' & s_hp), s_g12(12 downto 9));
                        s_st <= to_unsigned(4, 5);
                    when 4 =>
                        -- tilt step a virtual line = phase a pixel x tan; Distance x half flute
                        v_t := resize(s_tl, 26) + shift_left(resize(s_th, 26), 4);
                        if s_tneg = '1' then
                            s_tst <= -resize(shift_right(v_t, 8), 20);
                        else
                            s_tst <= resize(shift_right(v_t, 8), 20);
                        end if;
                        v_kk  := resize(s_kl, 18) + shift_left(resize(s_kh, 18), 4);
                        s_kd0 <= unsigned(v_kk(16 downto 8));
                        s_st  <= to_unsigned(5, 5);
                    when 5 =>
                        -- Kd = 2.625 x; the tilt turns about the middle line (540)
                        s_kd <= resize(s_kd0 & '0', 10) + resize(s_kd0(8 downto 1), 10) + resize(s_kd0(8 downto 3), 10);
                        s_ta <= shift_left(s_tst, 9) + shift_left(s_tst, 5);
                        s_st <= to_unsigned(6, 5);
                    when 6 =>
                        s_phr <= unsigned(shift_left(s_tst, 2) - s_ta);
                        s_vyl <= (others => '0');
                        s_x1o <= (others => '0');
                        s_v1o <= to_signed(16384, 16);
                        s_x2o <= to_signed(8192, 16);
                        s_v2o <= (others => '0');
                        s_cn  <= s_fstep;
                        s_st  <= to_unsigned(7, 5);
                    when 7 =>
                        if s_cn = 0 then
                            s_st <= to_unsigned(8, 5);
                        else
                            s_phs <= unsigned(signed(s_phs) + resize(s_spd, 20));
                            s_cn  <= s_cn - 1;
                        end if;
                    when 8 =>
                        s_lgo <= '1';
                        s_inc <= s_incn;
                        s_st  <= to_unsigned(18, 5);

                    -- line work
                    when 16 =>
                        v_vy  := s_vyl + resize(s_vstep_y, 19);
                        s_n   <= resize(v_vy(18 downto 8) - s_vyl(18 downto 8), 4);
                        s_vyl <= v_vy;
                        s_st  <= to_unsigned(17, 5);
                    when 17 =>
                        -- one step a virtual line: tilt, and two slow oscillators (the wander)
                        if s_n = 0 then
                            s_st <= to_unsigned(18, 5);
                        else
                            s_phr <= unsigned(signed(s_phr) + s_tst);
                            v_x1  := s_x1o + shift_right(s_v1o, 6);
                            v_v1  := s_v1o - shift_right(v_x1, 6);
                            v_x2  := s_x2o + shift_right(s_v2o, 5);
                            v_v2  := s_v2o - shift_right(v_x2, 5);
                            s_x1o <= v_x1; s_v1o <= v_v1; s_x2o <= v_x2; s_v2o <= v_v2;
                            s_n   <= s_n - 1;
                        end if;
                    when 18 =>
                        v_ws := resize(s_x1o, 17) + resize(s_x2o, 17);
                        s_ws <= v_ws(16 downto 6);
                        s_st <= to_unsigned(19, 5);
                    when 19 =>
                        s_wl <= f_mul(s_ws, s_g4(8 downto 5));
                        s_wh <= f_mul(s_ws, s_g4(12 downto 9));
                        s_st <= to_unsigned(20, 5);
                    when 20 =>
                        v_w   := resize(s_wl, 20) + shift_left(resize(s_wh, 20), 4);
                        s_phw <= unsigned(shift_left(v_w, 3));
                        s_pht <= s_phs + s_phr;
                        s_st  <= to_unsigned(21, 5);
                    when 21 =>
                        s_ph0 <= s_pht + s_phw;
                        s_st  <= to_unsigned(0, 5);
                    when others =>
                        -- idle: the end of an output line starts the line work
                        if s_avr(0) = '1' and s_rq(3) = '0' then
                            s_st <= to_unsigned(16, 5);
                        end if;
                end case;
            end if;
        end if;
    end process;

end architecture reeded;
