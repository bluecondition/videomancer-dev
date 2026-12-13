-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Popgrid
-- Author:              czartroniks
--
-- The camera as a wall of silkscreen prints: the whole picture repeated in a
-- grid, cut to two, three or four flat tones, every tile in its own inks.
--
-- Engine:
--   store    a small copy of the picture: 128 x 120 cells of tone (4 bits),
--            in two block-RAM banks by row parity. Each cell is the average
--            of part of its pixels; the tone is stretched over the field's
--            own darkest .. brightest cell before it is stored. A finished
--            row is copied in during horizontal blanking
--   tiles    every output pixel reads the copy at its place inside its tile
--            (a phase per pixel and per line), blended between two rows (one
--            from each bank) and between this cell and the one before it
--   inks     the tone, pulled lighter or darker per tile, is cut at one to
--            three levels; a table gives the tile's colourway; the colours
--            turn round the wheel (a chroma rotation) and march from tile to
--            tile with the slider
--   output   [1 2 1] on Y, U and V (edges replicated), blanked outside a
--            generated avid
--
-- Every tile shows the stored picture: the top tiles the last field, the
-- bottom tiles this one.
--
-- Latency: 24 clocks in every mode. processing_delay_clks = 24.
--
-- Register map:
--   registers_in(0)    K1 Grid     1, 2 x 2, 3 x 3, 4 x 4
--   registers_in(1)    K2 Tones    2, 3 or 4 flat tones
--   registers_in(2)    K3 Cut      where the tones are cut: mostly dark ink .. mostly light
--   registers_in(3)    K4 Uneven   how much each print is pulled lighter or darker than the next
--   registers_in(4)    K5 Inks     eight sets of eight colourways
--   registers_in(5)    K6 Video    camera strength: how much of the picture's tone is printed
--   registers_in(6)(0) S7  Flip    Mirrored / Same
--   registers_in(6)(1) S8  Hold    Live / Frozen
--   registers_in(6)(2) S9  Frame   Black / White
--   registers_in(6)(3) S10 Cells   Smooth / Blocks
--   registers_in(6)(4) S11 Source  Video / Osc
--   registers_in(7)    P12 Run     the inks march from tile to tile and turn round the wheel
--   registers_in(8)    timing ID (3 downto 0)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture popgrid of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 24;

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
    -- Tables: C_ROM = 8 sets x 8 colourways x 4 colours, Y / 4 & U & V (8 bits
    -- each, BT.601); C_SIN = a quarter sine x 64; C_TH = each tile's pull
    ---------------------------------------------------------------------------
    type t_rom is array (0 to 255) of natural range 0 to 16777215;
    constant C_ROM : t_rom := (
        2334331, 6392782, 10627739, 12218757, 1671808, 6397494, 8338875, 11888777,
        3252626, 8863083, 10583195, 12550272, 2915238, 7554498, 9281094, 12550272,
        3308137, 5873349, 11090068, 12550272, 1671552, 5006553, 11759752, 12550272,
        2927486, 7778899, 11486863, 12550272, 3240594, 8683443, 10583132, 12550272,
        1475200, 4742885, 9462331, 12550272, 1475200, 8017447, 6733981, 12550272,
        1475200, 4379810, 10567067, 12550272, 1475200, 9252006, 10001460, 12550272,
        1475200, 8888859, 7577285, 12550272, 1475200, 5614297, 10371171, 12550272,
        1475200, 9251934, 6472549, 12550272, 1475200, 4314202, 7038156, 12550272,
        4617106, 9081701, 12019327, 12483713, 5078378, 8422562, 10916463, 12483713,
        4362639, 9528937, 10649499, 12483713, 5597571, 7644284, 11431274, 12483713,
        4754798, 8875419, 10197633, 12483713, 4359062, 9534558, 11300497, 12483713,
        5074801, 8428183, 11567461, 12483713, 3774333, 10312836, 10851222, 12483713,
        1671297, 5594318, 11628935, 12550272, 1671297, 7890738, 11628935, 12550272,
        1671297, 4965800, 11628935, 12550272, 1671297, 9449880, 11628935, 12550272,
        1671297, 7906354, 11628935, 12550272, 1671297, 5609934, 11628935, 12550272,
        1671297, 8469336, 11628935, 12550272, 1671297, 3985256, 11628935, 12550272,
        3761815, 6603332, 9740161, 12550272, 4096859, 5601760, 11037589, 12550272,
        3054240, 8338734, 11436384, 12550272, 4676733, 4119943, 10459034, 12550272,
        3119721, 8208060, 11952511, 12550272, 2719141, 9144096, 10589547, 12550272,
        3827296, 6472658, 10256288, 12550272, 2204803, 10625913, 11168102, 12550272,
        2127761, 4482228, 8808366, 11893642, 2587501, 5927497, 10056783, 12156278,
        1937547, 3911584, 8366492, 11766150, 3042437, 7227022, 11226508, 12350850,
        2525551, 5676108, 9869650, 12092790, 2065811, 4230839, 8621233, 11830154,
        2715765, 6181216, 10311524, 12154746, 1610875, 2931314, 7451508, 11570046,
        2269301, 7776298, 11570017, 12550272, 2783912, 7226314, 10831767, 12550272,
        1942651, 6730552, 11243109, 12550272, 2716329, 8337082, 11616141, 12550272,
        2138753, 5750599, 10916458, 12550272, 3173795, 9513386, 11485314, 12550272,
        2334856, 4704853, 10589807, 12550272, 3565725, 10624410, 11093109, 12550272,
        11105428, 8755243, 4088714, 1475200, 11631721, 6072522, 3575138, 1475200,
        10850958, 9254760, 2656925, 1475200, 12216452, 5227612, 3761778, 1475200,
        11439212, 5335253, 2137462, 1475200, 10912919, 7952438, 2585502, 1475200,
        11693682, 4770200, 3503715, 1475200, 10328188, 8797348, 2398862, 1475200);
    type t_sin is array (0 to 127) of natural range 0 to 64;
    constant C_SIN : t_sin := (
        0, 2, 3, 5, 6, 8, 9, 11, 12, 14, 16, 17, 19, 20, 22, 23,
        24, 26, 27, 29, 30, 32, 33, 34, 36, 37, 38, 39, 41, 42, 43, 44,
        45, 46, 47, 48, 49, 50, 51, 52, 53, 54, 55, 56, 56, 57, 58, 59,
        59, 60, 60, 61, 61, 62, 62, 62, 63, 63, 63, 64, 64, 64, 64, 64,
        64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64,
        64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64,
        64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64,
        64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64, 64);
    type t_th is array (0 to 15) of integer range -8 to 7;
    constant C_TH : t_th := (
        3, -6, 7, -2, -8, 5, -4, 6, 1, -7, 4, -3, 6, -1, -5, 2);

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_st is array (0 to 8191) of std_logic_vector(3 downto 0);
    type t_qa is array (0 to 127) of std_logic_vector(15 downto 0);
    type t_qf is array (0 to 127) of std_logic_vector(3 downto 0);
    signal r_s0, r_s1 : t_st := (others => "0111");       -- the store: even rows, odd rows
    signal r_qa : t_qa := (others => (others => '0'));    -- column sums of the cell row being gathered
    signal r_qf : t_qf := (others => "0111");             -- the finished row, waiting for blanking
    signal s_q0, s_q1 : std_logic_vector(3 downto 0) := (others => '0');
    signal q_aq : std_logic_vector(15 downto 0) := (others => '0');
    signal q_fq : std_logic_vector(3 downto 0) := (others => '0');
    signal s_cq : std_logic_vector(23 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_s0 : signal is true;
    attribute no_rw_check of r_s1 : signal is true;
    attribute no_rw_check of r_qa : signal is true;
    attribute no_rw_check of r_qf : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class and the cell geometry that goes with it
    ---------------------------------------------------------------------------
    signal s_tid     : std_logic_vector(3 downto 0) := (others => '0');
    signal s_xc      : unsigned(1 downto 0) := (others => '0');          -- 0 = 1080, 1 = 720, 2 = SD
    signal s_vstep_x : unsigned(2 downto 0) := "010";
    signal s_vstep_y : unsigned(11 downto 0) := (others => '0');
    signal s_wm1     : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_fstep   : unsigned(3 downto 0) := (others => '0');
    signal q_cw      : unsigned(3 downto 0) := to_unsigned(15, 4);       -- cell width, pixels
    signal q_nc      : unsigned(7 downto 0) := to_unsigned(128, 8);      -- cells across
    signal q_hf      : unsigned(6 downto 0) := to_unsigned(64, 7);       -- half of that
    signal q_p8      : std_logic := '1';                                 -- 8 pixels of a cell are averaged (else 4)
    signal q_ch      : unsigned(3 downto 0) := to_unsigned(9, 4);        -- cell height, field lines
    signal q_ls      : unsigned(3 downto 0) := to_unsigned(8, 4);        -- lines of a cell that are averaged
    signal q_sh      : unsigned(2 downto 0) := to_unsigned(6, 3);        -- log2 of the samples in a cell
    signal q_nr      : unsigned(6 downto 0) := to_unsigned(120, 7);      -- cell rows
    signal q_bx      : unsigned(9 downto 0) := to_unsigned(273, 10);     -- cells per pixel x 4096, one tile across
    signal q_by      : unsigned(11 downto 0) := to_unsigned(455, 12);    -- rows per line x 4096, one tile down
    signal q_gx5     : std_logic := '1';                                 -- frame: 5 pixels (else 3)
    signal q_gy      : unsigned(2 downto 0) := to_unsigned(5, 3);        -- frame: field lines

    ---------------------------------------------------------------------------
    -- Generated avid (parity-locked start, fixed-width end): aurora / cubist
    ---------------------------------------------------------------------------
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt  : unsigned(10 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Input side ("cN" = N clocks after data_in; g_avid is c4, s_av(k) is c(4+k))
    ---------------------------------------------------------------------------
    signal s1_y, s1_u, s1_v : unsigned(9 downto 0) := (others => '0');
    signal s2_y   : unsigned(9 downto 0) := (others => '0');
    signal s3_l, s4_l, s5_l : unsigned(7 downto 0) := (others => '0');
    type t_sy is array (natural range <>) of std_logic_vector(2 downto 0);
    signal s_sy   : t_sy(1 to 23) := (others => (others => '0'));
    signal s_av   : std_logic_vector(22 downto 1) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';
    signal s_vx   : unsigned(12 downto 0) := (others => '0');
    signal s_vy   : unsigned(18 downto 0) := (others => '0');
    signal s_o1, s_o2 : unsigned(11 downto 0) := (others => '0');

    -- gather
    signal q_ivd  : std_logic_vector(5 downto 0) := (others => '0');
    signal q_xc   : unsigned(3 downto 0) := (others => '0');
    signal q_cx   : unsigned(6 downto 0) := (others => '0');
    signal q_hs, q_s0, q_s1 : unsigned(10 downto 0) := (others => '0');
    signal q_dp0, q_dp1 : std_logic := '0';
    signal q_dc0, q_dc1 : unsigned(6 downto 0) := (others => '0');
    signal q_ar   : unsigned(13 downto 0) := (others => '0');
    signal q_awd  : unsigned(13 downto 0) := (others => '0');
    signal q_awe  : std_logic := '0';
    signal q_awa  : unsigned(6 downto 0) := (others => '0');
    signal q_ly   : unsigned(3 downto 0) := (others => '0');
    signal q_ry   : unsigned(6 downto 0) := (others => '0');
    signal q_nv0, q_nv1, q_nv2 : std_logic := '0';
    signal q_nc0, q_nc1, q_nc2 : unsigned(6 downto 0) := (others => '0');
    signal q_avg  : unsigned(7 downto 0) := (others => '0');
    signal q_mn   : unsigned(7 downto 0) := (others => '1');
    signal q_mx   : unsigned(7 downto 0) := (others => '0');
    signal q_d    : signed(8 downto 0) := (others => '0');
    signal q_pl, q_ph : signed(12 downto 0) := (others => '0');
    signal q_fwd  : std_logic_vector(3 downto 0) := (others => '0');
    signal q_fwe  : std_logic := '0';
    signal q_fwa  : unsigned(6 downto 0) := (others => '0');
    -- copy into the store
    signal q_cgo  : std_logic := '0';
    signal q_cr   : unsigned(6 downto 0) := (others => '0');
    signal q_cn   : unsigned(7 downto 0) := (others => '0');
    signal q_cc, q_cc1, q_cc2 : unsigned(6 downto 0) := (others => '0');
    signal q_cv1, q_cv2 : std_logic := '0';
    signal q_fr   : std_logic_vector(3 downto 0) := (others => '0');
    signal q_swd  : std_logic_vector(3 downto 0) := (others => '0');
    signal q_swa  : unsigned(12 downto 0) := (others => '0');
    signal q_swe0, q_swe1 : std_logic := '0';

    ---------------------------------------------------------------------------
    -- Output side: the pixel's place in its tile is c8
    ---------------------------------------------------------------------------
    signal s_ph   : unsigned(19 downto 0) := (others => '0');            -- cell (8) . fraction (12)
    signal s_tx   : unsigned(1 downto 0) := (others => '0');
    signal s8_first, s8_inc : std_logic := '0';
    signal s_ra0, s_ra1 : unsigned(12 downto 0) := (others => '0');
    signal s9_g, s10_g, s11_g, s12_g, s13_g : unsigned(3 downto 0) := (others => '0');
    signal s9_first, s10_first, s11_first, s12_first : std_logic := '0';
    signal s9_inc, s10_inc, s11_inc, s12_inc : std_logic := '0';
    type t_tx is array (natural range <>) of std_logic_vector(1 downto 0);
    signal s_txp  : t_tx(9 to 15) := (others => (others => '0'));
    signal s_hgp  : std_logic_vector(17 downto 9) := (others => '0');    -- inside the frame, sideways
    signal s11_top, s11_bot : unsigned(3 downto 0) := (others => '0');
    signal s12_vb : unsigned(7 downto 0) := (others => '0');
    signal s13_v, s13_l : unsigned(7 downto 0) := (others => '0');
    signal s14_t  : unsigned(7 downto 0) := (others => '0');
    signal s14_b  : signed(7 downto 0) := (others => '0');
    signal s15_v  : unsigned(7 downto 0) := (others => '0');
    signal s16_ca : unsigned(7 downto 0) := (others => '0');
    signal s18_y  : unsigned(7 downto 0) := (others => '0');
    signal s18_u, s18_v, s18_un, s18_vn : signed(7 downto 0) := (others => '0');
    signal s19_y, s20_y : unsigned(7 downto 0) := (others => '0');
    signal s19_ucl, s19_vsl, s19_usl, s19_vcl : signed(10 downto 0) := (others => '0');
    signal s19_uch, s19_vsh, s19_ush, s19_vch : signed(11 downto 0) := (others => '0');
    signal s20_uc, s20_vs, s20_us, s20_vc : signed(14 downto 0) := (others => '0');
    signal s21_y, s21_u, s21_v : unsigned(9 downto 0) := (others => '0');
    signal s22_y, s22_u, s22_v : unsigned(9 downto 0) := (others => '0');
    signal s23_y, s23_u, s23_v : unsigned(9 downto 0) := (others => '0');
    signal s23_py, s23_pu, s23_pv : unsigned(9 downto 0) := (others => '0');

    -- per line
    signal l_st   : unsigned(1 downto 0) := (others => '0');
    signal s_vph  : unsigned(18 downto 0) := (others => '0');            -- row (7) . fraction (12)
    signal s_vn   : unsigned(19 downto 0) := (others => '0');
    signal s_ty   : unsigned(1 downto 0) := (others => '0');
    signal s_rb0, s_rb1 : unsigned(5 downto 0) := (others => '0');
    signal s_rodd : std_logic := '0';
    signal s_fy   : unsigned(3 downto 0) := (others => '0');
    signal s_vg   : std_logic := '0';
    signal s_cwb  : unsigned(2 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Controls and the field sequencer
    ---------------------------------------------------------------------------
    signal s_cv   : std_logic := '0';
    signal s_nf   : unsigned(3 downto 0) := (others => '0');
    signal s_h1, s_h2, s_h3, s_h4, s_h5, s_h6 : unsigned(9 downto 0) := (others => '0');
    signal s_g12  : unsigned(12 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_fcq  : unsigned(11 downto 0) := (others => '0');
    signal s_n    : unsigned(2 downto 0) := "011";                       -- tiles across, 1 .. 4
    signal s_nm1  : unsigned(1 downto 0) := "10";
    signal s_set  : unsigned(2 downto 0) := (others => '0');
    signal s_k4   : unsigned(3 downto 0) := (others => '0');
    signal s_cut  : signed(8 downto 0) := (others => '0');
    signal s_t1, s_t2, s_t3 : unsigned(8 downto 0) := (others => '1');
    signal s_sx   : unsigned(11 downto 0) := to_unsigned(819, 12);       -- cells per pixel x 4096
    signal s_sxm  : signed(20 downto 0) := (others => '0');              -- that, less a whole tile
    signal s_syv  : unsigned(13 downto 0) := to_unsigned(1365, 14);      -- rows per line x 4096
    signal s_glo  : unsigned(13 downto 0) := (others => '0');
    signal s_ghi  : unsigned(19 downto 0) := (others => '1');
    signal s_gvlo : unsigned(13 downto 0) := (others => '0');
    signal s_gvhi : unsigned(18 downto 0) := (others => '1');
    signal s_mnl, s_mxl : unsigned(7 downto 0) := (others => '0');       -- this field's darkest / brightest cell
    signal s_mne  : unsigned(7 downto 0) := (others => '0');             -- eased a quarter a field
    signal s_mxe  : unsigned(7 downto 0) := (others => '1');
    signal s_rv   : std_logic := '0';
    signal s_rng  : unsigned(7 downto 0) := (others => '1');
    signal s_ctr  : unsigned(7 downto 0) := to_unsigned(107, 8);         -- the tone that stays put when Video goes to 0
    signal s_gn   : unsigned(7 downto 0) := to_unsigned(32, 8);          -- tone gain, 32 = 1
    signal s_dv   : unsigned(13 downto 0) := (others => '0');
    signal s_rem  : unsigned(8 downto 0) := (others => '0');
    signal s_dq   : unsigned(7 downto 0) := (others => '0');
    signal s_racc : unsigned(15 downto 0) := (others => '0');
    signal s_shift : unsigned(2 downto 0) := (others => '0');
    signal s_ang  : unsigned(15 downto 0) := (others => '0');
    signal s_si   : unsigned(6 downto 0) := (others => '0');
    signal s_sv   : unsigned(6 downto 0) := (others => '0');
    signal s_cmag : unsigned(6 downto 0) := to_unsigned(64, 7);
    signal s_smag : unsigned(6 downto 0) := (others => '0');
    signal s_cneg, s_sneg : std_logic := '0';
    signal s_st   : unsigned(4 downto 0) := (others => '0');
    signal s_cn   : unsigned(4 downto 0) := (others => '0');

    signal s_out : t_video_stream_yuv444_30b;

begin

    ---------------------------------------------------------------------------
    -- Timing class (free running). Cells: 15 x 9 pixels at 1080p, 15 x 5 at
    -- 1080i, 10 x 6 at 720p, 6 x 2 .. 5 at SD; 128 (SD 120) across, 96 .. 120 down
    ---------------------------------------------------------------------------
    p_tid : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            s_vstep_y <= f_vstep_y(s_tid);
            case to_integer(unsigned(s_tid)) is
                when 0 | 4 | 8 | 12 =>
                    s_xc <= "10"; s_vstep_x <= "100"; s_wm1 <= to_unsigned(719, 11);
                    q_cw <= to_unsigned(6, 4); q_nc <= to_unsigned(120, 8); q_hf <= to_unsigned(60, 7);
                    q_p8 <= '0'; q_bx <= to_unsigned(682, 10); q_gx5 <= '0';
                when 5 | 6 | 14 =>
                    s_xc <= "01"; s_vstep_x <= "011"; s_wm1 <= to_unsigned(1279, 11);
                    q_cw <= to_unsigned(10, 4); q_nc <= to_unsigned(128, 8); q_hf <= to_unsigned(64, 7);
                    q_p8 <= '1'; q_bx <= to_unsigned(409, 10); q_gx5 <= '0';
                when others =>
                    s_xc <= "00"; s_vstep_x <= "010"; s_wm1 <= to_unsigned(1919, 11);
                    q_cw <= to_unsigned(15, 4); q_nc <= to_unsigned(128, 8); q_hf <= to_unsigned(64, 7);
                    q_p8 <= '1'; q_bx <= to_unsigned(273, 10); q_gx5 <= '1';
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 =>            -- 480i
                    q_ch <= to_unsigned(2, 4); q_ls <= to_unsigned(2, 4); q_sh <= to_unsigned(3, 3);
                    q_nr <= to_unsigned(120, 7); q_by <= to_unsigned(2048, 12); q_gy <= to_unsigned(1, 3);
                when 4 =>            -- 480p
                    q_ch <= to_unsigned(4, 4); q_ls <= to_unsigned(4, 4); q_sh <= to_unsigned(4, 3);
                    q_nr <= to_unsigned(120, 7); q_by <= to_unsigned(1024, 12); q_gy <= to_unsigned(2, 3);
                when 8 =>            -- 576i
                    q_ch <= to_unsigned(3, 4); q_ls <= to_unsigned(2, 4); q_sh <= to_unsigned(3, 3);
                    q_nr <= to_unsigned(96, 7); q_by <= to_unsigned(1365, 12); q_gy <= to_unsigned(1, 3);
                when 12 =>           -- 576p
                    q_ch <= to_unsigned(5, 4); q_ls <= to_unsigned(4, 4); q_sh <= to_unsigned(4, 3);
                    q_nr <= to_unsigned(115, 7); q_by <= to_unsigned(817, 12); q_gy <= to_unsigned(3, 3);
                when 5 | 6 | 14 =>   -- 720p
                    q_ch <= to_unsigned(6, 4); q_ls <= to_unsigned(4, 4); q_sh <= to_unsigned(5, 3);
                    q_nr <= to_unsigned(120, 7); q_by <= to_unsigned(682, 12); q_gy <= to_unsigned(3, 3);
                when 1 | 2 | 10 =>   -- 1080i
                    q_ch <= to_unsigned(5, 4); q_ls <= to_unsigned(4, 4); q_sh <= to_unsigned(5, 3);
                    q_nr <= to_unsigned(108, 7); q_by <= to_unsigned(819, 12); q_gy <= to_unsigned(3, 3);
                when others =>       -- 1080p
                    q_ch <= to_unsigned(9, 4); q_ls <= to_unsigned(8, 4); q_sh <= to_unsigned(6, 3);
                    q_nr <= to_unsigned(120, 7); q_by <= to_unsigned(455, 12); q_gy <= to_unsigned(5, 3);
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
    -- Input side: the source, its luma 0 .. 255, field and line marks
    ---------------------------------------------------------------------------
    p_in : process(clk)
        variable v_ls : std_logic;
        variable v_xp, v_yi, v_u1, v_u2 : unsigned(11 downto 0);
        variable v_t1 : unsigned(7 downto 0);
        variable v_t2 : unsigned(6 downto 0);
        variable v_e9 : unsigned(9 downto 0);
        variable v_l  : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            -- c1: input latch
            s1_y  <= unsigned(data_in.y);
            s1_u  <= unsigned(data_in.v);
            s1_v  <= unsigned(data_in.u);
            s_sy(1) <= data_in.field_n & data_in.vsync_n & data_in.hsync_n;
            for i in 2 to 23 loop
                s_sy(i) <= s_sy(i - 1);
            end loop;
            s_av <= s_av(21 downto 1) & g_avid;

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

            -- c2: the source. Osc = two sets of slow diagonal bands
            v_xp := s_vx(12 downto 1);
            v_u1 := v_xp + s_o1;
            v_u2 := v_xp - s_o2;
            if v_u1(8) = '1' then v_t1 := not v_u1(7 downto 0); else v_t1 := v_u1(7 downto 0); end if;
            if v_u2(7) = '1' then v_t2 := not v_u2(6 downto 0); else v_t2 := v_u2(6 downto 0); end if;
            if s_sw(4) = '1' then
                s2_y <= to_unsigned(64, 10) + resize(v_t1 & '0', 10) + resize(v_t2 & '0', 10);
            else
                s2_y <= s1_y;
            end if;

            -- c3 .. c5: luma above black, 0 .. 255, beside s_av(1)
            if s2_y > 64 then v_e9 := s2_y - 64; else v_e9 := (others => '0'); end if;
            v_l := resize(v_e9(9 downto 2), 9) + resize(v_e9(9 downto 5), 9) + resize(v_e9(9 downto 7), 9);
            if v_l(8) = '1' then
                s3_l <= to_unsigned(255, 8);
            else
                s3_l <= v_l(7 downto 0);
            end if;
            s4_l <= s3_l;
            s5_l <= s4_l;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Gather: the sum of part of each cell along the line, added to the
    -- cell's column sum (read, re-register, add, write: one block RAM). On a
    -- cell's last averaged line its tone is stretched and put in the row
    -- buffer; at the end of the cell row's last line the copy is started
    ---------------------------------------------------------------------------
    p_gat : process(clk)
        variable v_sum : unsigned(10 downto 0);
        variable v_new : unsigned(13 downto 0);
        variable v_cnt : boolean;
        variable v_avg : unsigned(7 downto 0);
        variable v_p   : signed(17 downto 0);
        variable v_t   : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            q_ivd <= q_ivd(4 downto 0) & s_av(1);

            -- g0
            if q_p8 = '1' then v_cnt := (q_xc(3) = '0'); else v_cnt := (q_xc(3 downto 2) = "00"); end if;
            if v_cnt then v_sum := q_hs + resize(s5_l, 11); else v_sum := q_hs; end if;
            q_dp0 <= '0';
            if s_av(1) = '1' then
                if q_xc = q_cw - 1 then
                    q_xc  <= (others => '0');
                    q_hs  <= (others => '0');
                    q_dp0 <= '1';
                    q_dc0 <= q_cx;
                    q_s0  <= v_sum;
                    if q_cx /= 127 then q_cx <= q_cx + 1; end if;
                else
                    q_xc <= q_xc + 1;
                    q_hs <= v_sum;
                end if;
            elsif q_ivd(5) = '0' then
                q_xc <= (others => '0');
                q_hs <= (others => '0');
                q_cx <= (others => '0');
            end if;
            -- g1
            q_ar  <= unsigned(q_aq(13 downto 0));
            q_s1  <= q_s0;
            q_dp1 <= q_dp0;
            q_dc1 <= q_dc0;
            -- g2
            if q_ly = 0 then
                v_new := resize(q_s1, 14);
            else
                v_new := q_ar + resize(q_s1, 14);
            end if;
            q_awd <= v_new;
            q_awa <= q_dc1;
            q_awe <= '0';
            if q_ly < q_ls then
                q_awe <= q_dp1;
            end if;
            case to_integer(q_sh) is
                when 6      => v_avg := v_new(13 downto 6);
                when 5      => v_avg := v_new(12 downto 5);
                when 4      => v_avg := v_new(11 downto 4);
                when others => v_avg := v_new(10 downto 3);
            end case;
            q_avg <= v_avg;
            q_nc0 <= q_dc1;
            q_nv0 <= '0';
            if q_ly = q_ls - 1 and s_sw(1) = '0' then
                q_nv0 <= q_dp1;
            end if;

            -- n1: the field's darkest and brightest cell; the cell's distance from the tone that stays put
            if s_fld = '1' then
                q_mn <= (others => '1');
                q_mx <= (others => '0');
            elsif q_nv0 = '1' then
                if q_avg < q_mn then q_mn <= q_avg; end if;
                if q_avg > q_mx then q_mx <= q_avg; end if;
            end if;
            q_d   <= signed('0' & q_avg) - signed('0' & s_ctr);
            q_nv1 <= q_nv0;
            q_nc1 <= q_nc0;
            -- n2, n3: x gain / 32, about 107; four bits, rounded
            q_pl  <= f_mul(q_d, s_gn(3 downto 0));
            q_ph  <= f_mul(q_d, s_gn(7 downto 4));
            q_nv2 <= q_nv1;
            q_nc2 <= q_nc1;
            v_p := resize(q_pl, 18) + shift_left(resize(q_ph, 18), 4);
            v_t := resize(shift_right(v_p, 5), 13) + 115;
            if v_t < 0 then
                q_fwd <= "0000";
            elsif v_t > 255 then
                q_fwd <= "1111";
            else
                q_fwd <= std_logic_vector(v_t(7 downto 4));
            end if;
            q_fwe <= q_nv2;
            q_fwa <= q_nc2;

            -- the end of a line (6 clocks after it, so the last cell is through)
            q_cgo <= '0';
            if q_ivd(5) = '1' and q_ivd(4) = '0' then
                if q_ly = q_ch - 1 then
                    q_ly <= (others => '0');
                    if q_ry < q_nr and s_sw(1) = '0' then
                        q_cgo <= '1';
                        q_cr  <= q_ry;
                    end if;
                    if q_ry /= 127 then q_ry <= q_ry + 1; end if;
                else
                    q_ly <= q_ly + 1;
                end if;
            end if;
            if s_fld = '1' then
                q_ly <= (others => '0');
                q_ry <= (others => '0');
            end if;
        end if;
    end process;

    p_rqa : process(clk)
    begin
        if rising_edge(clk) then
            if q_awe = '1' then
                r_qa(to_integer(q_awa)) <= "00" & std_logic_vector(q_awd);
            end if;
            q_aq <= r_qa(to_integer(q_cx));
        end if;
    end process;

    p_rqf : process(clk)
    begin
        if rising_edge(clk) then
            if q_fwe = '1' then
                r_qf(to_integer(q_fwa)) <= q_fwd;
            end if;
            q_fq <= r_qf(to_integer(q_cc));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Copy: the finished row into the store, in horizontal blanking, from the
    -- middle of the row outwards-and-round (the output line is still reading
    -- the row ends for a few clocks)
    ---------------------------------------------------------------------------
    p_cpy : process(clk)
    begin
        if rising_edge(clk) then
            if q_cgo = '1' then
                q_cn <= q_nc;
                q_cc <= q_hf;
            elsif q_cn /= 0 then
                q_cn <= q_cn - 1;
                if resize(q_cc, 8) = q_nc - 1 then
                    q_cc <= (others => '0');
                else
                    q_cc <= q_cc + 1;
                end if;
            end if;
            q_cv1 <= '0';
            if q_cn /= 0 and q_cgo = '0' then
                q_cv1 <= '1';
            end if;
            q_cc1 <= q_cc;
            q_cv2 <= q_cv1;
            q_cc2 <= q_cc1;
            q_fr  <= q_fq;
            q_swd  <= q_fr;
            q_swa  <= q_cr(6 downto 1) & q_cc2;
            q_swe0 <= q_cv2 and not q_cr(0);
            q_swe1 <= q_cv2 and q_cr(0);
        end if;
    end process;

    p_rs0 : process(clk)
    begin
        if rising_edge(clk) then
            if q_swe0 = '1' then
                r_s0(to_integer(q_swa)) <= q_swd;
            end if;
            s_q0 <= r_s0(to_integer(s_ra0));
        end if;
    end process;

    p_rs1 : process(clk)
    begin
        if rising_edge(clk) then
            if q_swe1 = '1' then
                r_s1(to_integer(q_swa)) <= q_swd;
            end if;
            s_q1 <= r_s1(to_integer(s_ra1));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Per line: the row phase steps on, a tile down when it runs off the copy
    ---------------------------------------------------------------------------
    p_lin : process(clk)
        variable v_r  : unsigned(6 downto 0);
        variable v_r1 : unsigned(7 downto 0);
        variable v_c  : unsigned(4 downto 0);
    begin
        if rising_edge(clk) then
            if s_fld = '1' then
                s_vph <= (others => '0');
                s_ty  <= (others => '0');
                l_st  <= "11";
            else
                case l_st is
                    when "00" =>
                        if s_av(22) = '1' and s_av(21) = '0' then
                            l_st <= "01";
                        end if;
                    when "01" =>
                        s_vn <= resize(s_vph, 20) + resize(s_syv, 20);
                        l_st <= "10";
                    when "10" =>
                        if s_vn(19 downto 12) >= resize(q_nr, 8) then
                            if s_ty /= s_nm1 then
                                s_vph(18 downto 12) <= resize(s_vn(19 downto 12) - resize(q_nr, 8), 7);
                                s_vph(11 downto 0)  <= s_vn(11 downto 0);
                                s_ty <= s_ty + 1;
                            else
                                s_vph <= (q_nr - 1) & x"FFF";
                            end if;
                        else
                            s_vph <= s_vn(18 downto 0);
                        end if;
                        l_st <= "11";
                    when others =>
                        v_r  := s_vph(18 downto 12);
                        v_r1 := resize(v_r, 8) + 1;
                        s_rodd <= v_r(0);
                        s_rb1  <= v_r(6 downto 1);
                        s_rb0  <= v_r1(6 downto 1);
                        if v_r = q_nr - 1 or s_sw(3) = '1' then
                            s_fy <= (others => '0');
                        else
                            s_fy <= s_vph(11 downto 8);
                        end if;
                        s_vg <= '0';
                        if s_vph < resize(s_gvlo, 19) or s_vph > s_gvhi then
                            s_vg <= '1';
                        end if;
                        v_c   := resize(s_ty, 5) + resize(s_ty & '0', 5) + resize(s_shift, 5);
                        s_cwb <= v_c(2 downto 0);
                        l_st  <= "00";
                end case;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Output side
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_a   : unsigned(20 downto 0);
        variable v_b   : signed(21 downto 0);
        variable v_cell, v_col : unsigned(6 downto 0);
        variable v_mir : std_logic;
        variable v_d5  : signed(4 downto 0);
        variable v_m9  : signed(8 downto 0);
        variable v_vb  : signed(9 downto 0);
        variable v_e   : signed(8 downto 0);
        variable v_m13 : signed(12 downto 0);
        variable v_t   : signed(13 downto 0);
        variable v_bm  : signed(7 downto 0);
        variable v_s   : signed(10 downto 0);
        variable v_v9  : unsigned(8 downto 0);
        variable v_bd  : unsigned(1 downto 0);
        variable v_cw  : unsigned(2 downto 0);
        variable v_rua, v_rub, v_rva, v_rvb : signed(7 downto 0);
        variable v_x   : signed(15 downto 0);
        variable v_c   : signed(11 downto 0);
        variable v_nx, v_pv : unsigned(9 downto 0);
        variable v_f   : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- c8: the pixel's place in its tile (cells, 12 fraction bits); the next tile when it runs off the copy
            v_a := resize(s_ph, 21) + resize(s_sx, 21);
            v_b := signed(resize(s_ph, 22)) + resize(s_sxm, 22);
            s8_first <= '0';
            s8_inc   <= '0';
            if s_av(3) = '1' and s_av(4) = '0' then
                s_ph     <= (others => '0');
                s_tx     <= (others => '0');
                s8_first <= '1';
            elsif s_av(3) = '1' then
                if v_b >= 0 then
                    if s_tx /= s_nm1 then
                        s_ph     <= unsigned(v_b(19 downto 0));
                        s_tx     <= s_tx + 1;
                        s8_first <= '1';
                    end if;
                else
                    s_ph <= v_a(19 downto 0);
                    if v_a(19 downto 12) /= s_ph(19 downto 12) then
                        s8_inc <= '1';
                    end if;
                end if;
            end if;

            -- c9: the store addresses (Mirrored: every other tile reads the row backwards); inside the frame?
            v_cell := s_ph(18 downto 12);
            v_mir  := (not s_sw(0)) and (s_tx(0) xor s_ty(0));
            if v_mir = '1' then
                v_col := resize(q_nc - 1, 7) - v_cell;
            else
                v_col := v_cell;
            end if;
            s_ra0 <= s_rb0 & v_col;
            s_ra1 <= s_rb1 & v_col;
            if s_sw(3) = '1' then
                s9_g <= (others => '0');
            else
                s9_g <= s_ph(11 downto 8);
            end if;
            s9_first <= s8_first;
            s9_inc   <= s8_inc;
            s_txp(9) <= std_logic_vector(s_tx);
            for i in 10 to 15 loop
                s_txp(i) <= s_txp(i - 1);
            end loop;
            s_hgp(9) <= '0';
            if s_ph < resize(s_glo, 20) or s_ph > s_ghi then
                s_hgp(9) <= '1';
            end if;
            s_hgp(17 downto 10) <= s_hgp(16 downto 9);
            -- c10: the two rows come out of the block RAMs
            s10_g <= s9_g; s10_first <= s9_first; s10_inc <= s9_inc;
            -- c11: re-register; which bank is the upper row
            if s_rodd = '1' then
                s11_top <= unsigned(s_q1); s11_bot <= unsigned(s_q0);
            else
                s11_top <= unsigned(s_q0); s11_bot <= unsigned(s_q1);
            end if;
            s11_g <= s10_g; s11_first <= s10_first; s11_inc <= s10_inc;
            -- c12: blend down, 0 .. 240
            v_d5 := signed('0' & s11_bot) - signed('0' & s11_top);
            v_m9 := f_mul(v_d5, s_fy);
            v_vb := signed("00" & s11_top & "0000") + resize(v_m9, 10);
            s12_vb <= unsigned(v_vb(7 downto 0));
            s12_g <= s11_g; s12_first <= s11_first; s12_inc <= s11_inc;
            -- c13: this cell and the one before it
            s13_v <= s12_vb;
            if s12_first = '1' then
                s13_l <= s12_vb;
            elsif s12_inc = '1' then
                s13_l <= s13_v;
            end if;
            s13_g <= s12_g;
            -- c14: blend along; the tile's pull (lighter or darker than its neighbours)
            v_e   := signed('0' & s13_v) - signed('0' & s13_l);
            v_m13 := f_mul(v_e, s13_g);
            v_t   := signed("00" & s13_l & "0000") + resize(v_m13, 14);
            s14_t <= unsigned(v_t(11 downto 4));
            v_bm  := f_mul(to_signed(C_TH(to_integer(s_ty & unsigned(s_txp(13)))), 4), s_k4);
            s14_b <= v_bm;
            -- c15: tone + pull + Cut, 0 .. 255
            v_s := signed("000" & s14_t) + resize(shift_right(s14_b, 1), 11) + resize(s_cut, 11);
            if v_s < 0 then
                s15_v <= (others => '0');
            elsif v_s > 255 then
                s15_v <= (others => '1');
            else
                s15_v <= unsigned(v_s(7 downto 0));
            end if;
            -- c16: the flat tone; the tile's colourway
            v_v9 := '0' & s15_v;
            v_bd := "00";
            if v_v9 >= s_t1 then v_bd := "01"; end if;
            if v_v9 >= s_t2 then v_bd := "10"; end if;
            if v_v9 >= s_t3 then v_bd := "11"; end if;
            v_cw := s_cwb + resize(unsigned(s_txp(15)), 3);
            s16_ca <= s_set & v_cw & v_bd;
            -- c17: the ink
            s_cq <= std_logic_vector(to_unsigned(C_ROM(to_integer(s16_ca)), 24));
            -- c18: re-register; the frame between tiles
            if s_hgp(17) = '1' or s_vg = '1' then
                if s_sw(2) = '1' then
                    s18_y <= to_unsigned(182, 8);
                else
                    s18_y <= to_unsigned(22, 8);
                end if;
                s18_u  <= (others => '0');
                s18_v  <= (others => '0');
                s18_un <= (others => '0');
                s18_vn <= (others => '0');
            else
                s18_y  <= unsigned(s_cq(23 downto 16));
                s18_u  <= signed(s_cq(15 downto 8) xor x"80");
                s18_v  <= signed(s_cq(7 downto 0) xor x"80");
                s18_un <= -signed(s_cq(15 downto 8) xor x"80");
                s18_vn <= -signed(s_cq(7 downto 0) xor x"80");
            end if;
            -- c19 .. c21: the colours turn round the wheel: u' = u cos - v sin, v' = u sin + v cos. The signs
            -- of the sine and cosine pick u or -u (v or -v) before the products, so the last stage is one add
            if s_cneg = '1' then v_rua := s18_un; v_rvb := s18_vn; else v_rua := s18_u; v_rvb := s18_v; end if;
            if s_sneg = '1' then v_rva := s18_v;  v_rub := s18_un; else v_rva := s18_vn; v_rub := s18_u; end if;
            s19_ucl <= f_mul(v_rua, s_cmag(2 downto 0));
            s19_uch <= f_mul(v_rua, s_cmag(6 downto 3));
            s19_vsl <= f_mul(v_rva, s_smag(2 downto 0));
            s19_vsh <= f_mul(v_rva, s_smag(6 downto 3));
            s19_usl <= f_mul(v_rub, s_smag(2 downto 0));
            s19_ush <= f_mul(v_rub, s_smag(6 downto 3));
            s19_vcl <= f_mul(v_rvb, s_cmag(2 downto 0));
            s19_vch <= f_mul(v_rvb, s_cmag(6 downto 3));
            s19_y   <= s18_y;
            s20_uc <= resize(s19_ucl, 15) + shift_left(resize(s19_uch, 15), 3);
            s20_vs <= resize(s19_vsl, 15) + shift_left(resize(s19_vsh, 15), 3);
            s20_us <= resize(s19_usl, 15) + shift_left(resize(s19_ush, 15), 3);
            s20_vc <= resize(s19_vcl, 15) + shift_left(resize(s19_vch, 15), 3);
            s20_y  <= s19_y;
            -- c21: sum / 16 about 512 (the top bit turned over), held inside 64 .. 960
            v_x := resize(s20_uc, 16) + resize(s20_vs, 16);
            v_c := v_x(15 downto 4);
            if v_c < -448 then
                s21_u <= to_unsigned(64, 10);
            elsif v_c > 448 then
                s21_u <= to_unsigned(960, 10);
            else
                s21_u <= unsigned((not v_c(9)) & v_c(8 downto 0));
            end if;
            v_x := resize(s20_us, 16) + resize(s20_vc, 16);
            v_c := v_x(15 downto 4);
            if v_c < -448 then
                s21_v <= to_unsigned(64, 10);
            elsif v_c > 448 then
                s21_v <= to_unsigned(960, 10);
            else
                s21_v <= unsigned((not v_c(9)) & v_c(8 downto 0));
            end if;
            s21_y <= s20_y & "00";

            -- c23: [1 2 1] / 4 on Y, U and V, the line's end pixels repeated
            s22_y <= s21_y; s22_u <= s21_u; s22_v <= s21_v;
            s23_py <= s22_y; s23_pu <= s22_u; s23_pv <= s22_v;
            if s_av(17) = '1' then v_nx := s21_y; else v_nx := s22_y; end if;
            if s_av(19) = '1' then v_pv := s23_py; else v_pv := s22_y; end if;
            v_f := resize(v_nx, 12) + resize(s22_y & '0', 12) + resize(v_pv, 12) + 2;
            s23_y <= v_f(11 downto 2);
            if s_av(17) = '1' then v_nx := s21_u; else v_nx := s22_u; end if;
            if s_av(19) = '1' then v_pv := s23_pu; else v_pv := s22_u; end if;
            v_f := resize(v_nx, 12) + resize(s22_u & '0', 12) + resize(v_pv, 12) + 2;
            s23_u <= v_f(11 downto 2);
            if s_av(17) = '1' then v_nx := s21_v; else v_nx := s22_v; end if;
            if s_av(19) = '1' then v_pv := s23_pv; else v_pv := s22_v; end if;
            v_f := resize(v_nx, 12) + resize(s22_v & '0', 12) + resize(v_pv, 12) + 2;
            s23_v <= v_f(11 downto 2);

            -- c24: gate
            if s_av(19) = '1' then
                s_out.y <= std_logic_vector(s23_y);
                s_out.u <= std_logic_vector(s23_v);
                s_out.v <= std_logic_vector(s23_u);
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= s_av(19);
            s_out.field_n <= s_sy(23)(2);
            s_out.vsync_n <= s_sy(23)(1);
            s_out.hsync_n <= s_sy(23)(0);
        end if;
    end process;

    data_out <= s_out;

    ---------------------------------------------------------------------------
    -- Field sequencer: knobs, the march and the turn, the tone range and its
    -- gain (one divide), the steps and frame widths for this grid
    ---------------------------------------------------------------------------
    p_seq : process(clk)
        variable v_k   : unsigned(9 downto 0);
        variable v_z3  : unsigned(11 downto 0);
        variable v_e   : signed(8 downto 0);
        variable v_e2  : signed(8 downto 0);
        variable v_rg  : unsigned(7 downto 0);
        variable v_ra  : unsigned(16 downto 0);
        variable v_rm  : unsigned(9 downto 0);
        variable v_df  : signed(10 downto 0);
        variable v_sx  : unsigned(11 downto 0);
        variable v_sy  : unsigned(13 downto 0);
        variable v_g   : unsigned(13 downto 0);
        variable v_a8  : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            if s_fld = '1' then
                -- knobs: the rotaries hold inside +-3 counts (they follow freely for the first 15 fields);
                -- Run glides an eighth of the way a field
                v_k := unsigned(registers_in(0));
                if s_nf /= 15 or f_move(v_k, s_h1) then s_h1 <= v_k; end if;
                v_k := unsigned(registers_in(1));
                if s_nf /= 15 or f_move(v_k, s_h2) then s_h2 <= v_k; end if;
                v_k := unsigned(registers_in(2));
                if s_nf /= 15 or f_move(v_k, s_h3) then s_h3 <= v_k; end if;
                v_k := unsigned(registers_in(3));
                if s_nf /= 15 or f_move(v_k, s_h4) then s_h4 <= v_k; end if;
                v_k := unsigned(registers_in(4));
                if s_nf /= 15 or f_move(v_k, s_h5) then s_h5 <= v_k; end if;
                v_k := unsigned(registers_in(5));
                if s_nf /= 15 or f_move(v_k, s_h6) then s_h6 <= v_k; end if;
                if s_nf /= 15 then s_nf <= s_nf + 1; end if;
                if s_cv = '0' then
                    s_g12 <= unsigned(registers_in(7)) & "000";
                else
                    s_g12 <= f_glide(unsigned(registers_in(7)), s_g12);
                end if;
                s_cv  <= '1';
                s_sw  <= registers_in(6)(4 downto 0);
                s_fcq <= s_fcq + resize(s_fstep, 12);
                s_mnl <= q_mn;
                s_mxl <= q_mx;
                s_cn  <= '0' & s_fstep;
                s_st  <= to_unsigned(1, 5);
            else
                case to_integer(s_st) is
                    when 1 =>
                        -- Run: still (and the inks as printed) below 16; else a march of up to 7 steps a second
                        -- and a turn of up to half a round a second
                        if s_g12(12 downto 7) = 0 then
                            s_shift <= (others => '0');
                            s_ang   <= (others => '0');
                            s_racc  <= (others => '0');
                            s_st    <= to_unsigned(2, 5);
                        elsif s_cn = 0 then
                            s_st <= to_unsigned(2, 5);
                        else
                            v_ra := resize(s_racc, 17) + resize(s_g12(12 downto 2), 17);
                            s_racc <= v_ra(15 downto 0);
                            if v_ra(16) = '1' then
                                s_shift <= s_shift + 1;
                            end if;
                            s_ang <= s_ang + resize(s_g12(12 downto 6), 16);
                            s_cn  <= s_cn - 1;
                        end if;
                    when 2 =>
                        -- Grid 1 .. 4, Tones 2 .. 4, Inks 1 .. 8, Uneven, Cut
                        s_n   <= resize(s_h1(9 downto 8), 3) + 1;
                        s_nm1 <= s_h1(9 downto 8);
                        s_set <= s_h5(9 downto 7);
                        s_k4  <= s_h4(9 downto 6);
                        s_cut <= signed('0' & s_h3(9 downto 2)) - 128;
                        v_z3 := resize(s_h2 & '0', 12) + resize(s_h2, 12);
                        case to_integer(v_z3(11 downto 10)) is
                            when 0      => s_t1 <= to_unsigned(120, 9); s_t2 <= to_unsigned(120, 9); s_t3 <= to_unsigned(300, 9);
                            when 1      => s_t1 <= to_unsigned(80, 9);  s_t2 <= to_unsigned(160, 9); s_t3 <= to_unsigned(300, 9);
                            when others => s_t1 <= to_unsigned(60, 9);  s_t2 <= to_unsigned(120, 9); s_t3 <= to_unsigned(180, 9);
                        end case;
                        s_st <= to_unsigned(3, 5);
                    when 3 =>
                        -- the darkest and brightest cell, eased a quarter a field (Frozen: left alone)
                        if s_sw(1) = '0' and s_mxl >= s_mnl then
                            if s_rv = '0' then
                                s_mne <= s_mnl;
                                s_mxe <= s_mxl;
                                s_rv  <= '1';
                            else
                                v_e  := signed('0' & s_mnl) - signed('0' & s_mne);
                                v_e2 := shift_right(v_e, 2);
                                s_mne <= unsigned(signed(s_mne) + v_e2(7 downto 0));
                                v_e  := signed('0' & s_mxl) - signed('0' & s_mxe);
                                v_e2 := shift_right(v_e, 2);
                                s_mxe <= unsigned(signed(s_mxe) + v_e2(7 downto 0));
                            end if;
                        end if;
                        s_st <= to_unsigned(4, 5);
                    when 4 =>
                        -- the range, at least 40; Video x 10 / range = the gain (32 = 1)
                        if s_mxe > s_mne and s_mxe - s_mne > 40 then
                            v_rg := s_mxe - s_mne;
                        else
                            v_rg := to_unsigned(40, 8);
                        end if;
                        s_rng <= v_rg;
                        s_dv  <= resize(s_h6 & "000", 14) + resize(s_h6 & '0', 14);
                        s_rem <= (others => '0');
                        s_dq  <= (others => '0');
                        s_cn  <= to_unsigned(14, 5);
                        s_st  <= to_unsigned(5, 5);
                    when 5 =>
                        if s_cn = 0 then
                            s_gn <= s_dq;
                            s_st <= to_unsigned(6, 5);
                        else
                            v_rm := s_rem & s_dv(13);
                            v_df := signed('0' & v_rm) - signed("000" & s_rng);
                            s_dv <= s_dv(12 downto 0) & '0';
                            if v_df >= 0 then
                                s_rem <= unsigned(v_df(8 downto 0));
                                if s_dq(7) = '1' then
                                    s_dq <= (others => '1');
                                else
                                    s_dq <= s_dq(6 downto 0) & '1';
                                end if;
                            else
                                s_rem <= v_rm(8 downto 0);
                                if s_dq(7) = '1' then
                                    s_dq <= (others => '1');
                                else
                                    s_dq <= s_dq(6 downto 0) & '0';
                                end if;
                            end if;
                            s_cn <= s_cn - 1;
                        end if;
                    when 6 =>
                        -- the tone that stays put: 0.42 of the way up the range
                        s_ctr <= s_mne + resize(s_rng(7 downto 2), 8) + resize(s_rng(7 downto 3), 8)
                                 + resize(s_rng(7 downto 5), 8) + resize(s_rng(7 downto 6), 8);
                        -- the steps for this grid: n x one tile's
                        v_sx := (others => '0');
                        if s_n(0) = '1' then v_sx := resize(q_bx, 12); end if;
                        if s_n(1) = '1' then v_sx := v_sx + resize(q_bx & '0', 12); end if;
                        if s_n(2) = '1' then v_sx := resize(q_bx & "00", 12); end if;
                        s_sx <= v_sx;
                        s_st <= to_unsigned(7, 5);
                    when 7 =>
                        v_sy := (others => '0');
                        if s_n(0) = '1' then v_sy := resize(q_by, 14); end if;
                        if s_n(1) = '1' then v_sy := v_sy + resize(q_by & '0', 14); end if;
                        if s_n(2) = '1' then v_sy := resize(q_by & "00", 14); end if;
                        s_syv <= v_sy;
                        s_sxm <= signed(resize(s_sx, 21)) - signed('0' & q_nc & x"000");
                        s_st <= to_unsigned(8, 5);
                    when 8 =>
                        -- the frame: 5 (3) pixels each side of a tile's edge
                        if q_gx5 = '1' then
                            v_g := resize(s_sx, 14) + resize(s_sx & "00", 14);
                        else
                            v_g := resize(s_sx, 14) + resize(s_sx & '0', 14);
                        end if;
                        s_glo <= v_g;
                        s_st  <= to_unsigned(9, 5);
                    when 9 =>
                        s_ghi <= (q_nc & x"000") - resize(s_glo, 20);
                        -- and 1 .. 5 lines above and below
                        case to_integer(q_gy) is
                            when 1      => v_g := s_syv;
                            when 2      => v_g := s_syv(12 downto 0) & '0';
                            when 3      => v_g := s_syv + (s_syv(12 downto 0) & '0');
                            when others => v_g := s_syv + (s_syv(11 downto 0) & "00");
                        end case;
                        s_gvlo <= v_g;
                        s_st   <= to_unsigned(10, 5);
                    when 10 =>
                        s_gvhi <= (q_nr & x"000") - resize(s_gvlo, 19);
                        -- the turn: sine first
                        v_a8 := s_ang(15 downto 8);
                        if v_a8(6) = '1' then
                            s_si <= to_unsigned(64, 7) - resize(v_a8(5 downto 0), 7);
                        else
                            s_si <= resize(v_a8(5 downto 0), 7);
                        end if;
                        s_st <= to_unsigned(11, 5);
                    when 11 =>
                        s_sv <= to_unsigned(C_SIN(to_integer(s_si)), 7);
                        s_st <= to_unsigned(12, 5);
                    when 12 =>
                        s_smag <= s_sv;
                        s_sneg <= s_ang(15);
                        -- cosine = sine a quarter turn on
                        v_a8 := s_ang(15 downto 8) + 64;
                        if v_a8(6) = '1' then
                            s_si <= to_unsigned(64, 7) - resize(v_a8(5 downto 0), 7);
                        else
                            s_si <= resize(v_a8(5 downto 0), 7);
                        end if;
                        s_st <= to_unsigned(13, 5);
                    when 13 =>
                        s_sv <= to_unsigned(C_SIN(to_integer(s_si)), 7);
                        s_st <= to_unsigned(14, 5);
                    when 14 =>
                        v_a8 := s_ang(15 downto 8) + 64;
                        s_cmag <= s_sv;
                        s_cneg <= v_a8(7);
                        s_st   <= to_unsigned(0, 5);
                    when others => null;
                end case;
            end if;
        end if;
    end process;

end architecture popgrid;
