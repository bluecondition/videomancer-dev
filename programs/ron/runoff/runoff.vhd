-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Runoff
-- Author:              czartroniks
--
-- Rain falls on the picture and runs down it. The screen is a grid of small
-- cells; every scan line is the next row of cells, and each cell hands its
-- water to whichever of the three cells below it is darkest (a river model:
-- water runs downhill, and the picture's tones are the hills). Streams join
-- into rivers that are drawn brighter and wider the more water they carry.
-- Bright parts of the picture are solid ground: rain does not start there,
-- and water that reaches them dries up or slides along their edges.
--
-- Engine:
--   camera   luma less black, x Camera, boxed over 16 and 32 pixels (8 and
--            16 at SD), each box slewed down the screen per cell: the coarse
--            one routes the water (steady under camera noise), the fine one
--            decides what is solid
--   cells    2 x 2 virtual 1080-line units: 960 across at HD, 720 at SD
--   step     at the end of each scan line, one cell row a clock: every cell
--            keeps F - F/128 - loss and hands it to the lowest-cost cell of the
--            three below (cost = the coarse level, + a frame-steady hash noise
--            x Wander); each cell below adds its rain. 480i / 576i take two
--            steps a line, so the picture keeps its proportions
--   lines    r_w the water of the last row (16 bits); r_c each cell's level
--            step and level; r_s both slews; r_d the water in eighth-octaves
--            for the display; r_t per level: rain and loss (refilled once a
--            field from the controls)
--   display  a 7-cell window: brightness from the water's eighth-octaves,
--            neighbours drawn over a pixel if their water reaches that far
--            (Width), the drops' dash factor per line, Glow / Ink, White /
--            Water colour
--   output   [1 2 1] on Y, U and V; luma capped near 765; a generated avid
--            (parity-locked start, the source's width) carries the gate
--
-- Latency: 24 clocks in every mode. processing_delay_clks = 24.
--
-- Register map:
--   registers_in(0)    K1 Shelter  how much the bright parts shelter: rain stops, water dries
--   registers_in(1)    K2 Wander   the streams' wandering (cost noise)
--   registers_in(2)    K3 Rivers   how much water a stream needs before it is drawn
--   registers_in(3)    K4 Width    thin lines .. the big rivers drawn wide
--   registers_in(4)    K5 Flow     drops running down the streams (0 = still)
--   registers_in(5)    K6 Camera   camera strength (0 = the picture of a black input)
--   registers_in(6)(0) S7  Ink     Glow / Ink
--   registers_in(6)(1) S8  Rule    Shelter / Seek (water runs to the bright side)
--   registers_in(6)(2) S9  Colour  White / Water
--   registers_in(6)(3) S10 Rain    Even / Shaded (more rain on the dark parts)
--   registers_in(6)(4) S11 Source  Video / Osc
--   registers_in(7)    P12 Rain    how much rain falls
--   registers_in(8)    timing ID (3 downto 0)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture runoff of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 24;
    -- "cN" = a register that holds source pixel k N clocks after data_in carried it
    -- (the generated avid is at c4); the sync ring is read so that the output is c24.
    constant C_RING : natural := C_PROCESSING_DELAY_CLKS - 3;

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

    -- unsigned x unsigned through f_mul
    function f_umul(a : unsigned; g : unsigned) return unsigned is
        variable r : signed(a'length + g'length downto 0);
    begin
        r := f_mul(signed('0' & a), g);
        return unsigned(r(a'length + g'length - 1 downto 0));
    end function;

    -- a held knob follows once it is 4 or more counts away
    function f_move(k, h : unsigned(9 downto 0)) return boolean is
        variable d : signed(10 downto 0);
    begin
        d := signed(resize(k, 11)) - signed(resize(h, 11));
        return not (d(10 downto 2) = "000000000" or d(10 downto 2) = "111111111");
    end function;

    -- knob -> ((32 + t[6:2]) << t[9:7]) >> 5: 1 .. 252, doubling every 128 counts
    function f_exp(t : unsigned(9 downto 0)) return unsigned is
        variable b : unsigned(12 downto 0);
    begin
        b := resize(("1" & t(6 downto 2)), 13);
        case to_integer(t(9 downto 7)) is
            when 0      => null;
            when 1      => b := b(11 downto 0) & "0";
            when 2      => b := b(10 downto 0) & "00";
            when 3      => b := b(9 downto 0) & "000";
            when 4      => b := b(8 downto 0) & "0000";
            when 5      => b := b(7 downto 0) & "00000";
            when 6      => b := b(6 downto 0) & "000000";
            when others => b := b(5 downto 0) & "0000000";
        end case;
        return b(12 downto 5);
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

    -- brightness over 20 eighth-octaves of water (a smoothstep)
    type t_ramp is array (0 to 31) of natural range 0 to 255;
    constant C_RAMP : t_ramp := (
        0, 2, 7, 15, 27, 40, 55, 72, 90, 108, 128, 147, 165, 183, 200, 215,
        228, 240, 248, 253, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255);

    function f_ramp(i : unsigned(4 downto 0)) return unsigned is
    begin
        return to_unsigned(C_RAMP(to_integer(i)), 8);
    end function;

    -- the drops: one dash over 96 virtual rows (256 = full brightness)
    type t_dash is array (0 to 255) of std_logic_vector(15 downto 0);
    function f_dash_init return t_dash is
        type t_d96 is array (0 to 95) of natural range 0 to 256;
        constant C_D : t_d96 := (
            64, 65, 68, 72, 78, 86, 94, 103, 114, 125, 136, 148, 160, 172, 184, 195,
            206, 217, 226, 234, 242, 248, 252, 255, 256, 256, 256, 256, 256, 256, 256, 256,
            256, 256, 256, 256, 256, 256, 256, 256, 256, 256, 256, 256, 256, 256, 256, 256,
            256, 256, 256, 256, 256, 256, 256, 256, 256, 256, 256, 255, 254, 252, 249, 246,
            242, 237, 232, 227, 221, 215, 209, 202, 195, 188, 181, 173, 166, 159, 151, 144,
            136, 129, 122, 115, 109, 102, 96, 91, 86, 81, 77, 73, 70, 67, 66, 64);
        variable r : t_dash;
    begin
        for i in 0 to 255 loop
            if i < 96 then
                r(i) := std_logic_vector(to_unsigned(C_D(i), 16));
            else
                r(i) := std_logic_vector(to_unsigned(256, 16));
            end if;
        end loop;
        return r;
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_wline is array (0 to 1023) of std_logic_vector(15 downto 0);
    type t_cline is array (0 to 1023) of std_logic_vector(15 downto 0);
    type t_sline is array (0 to 1023) of std_logic_vector(31 downto 0);
    type t_dline is array (0 to 1023) of std_logic_vector(7 downto 0);
    type t_tab   is array (0 to 255) of std_logic_vector(15 downto 0);
    type t_ring  is array (0 to 255) of std_logic_vector(15 downto 0);

    signal r_w   : t_wline := (others => (others => '0'));   -- water of the last cell row
    signal r_c   : t_cline := (others => (others => '0'));   -- per cell: level step E, level L8
    signal r_s   : t_sline := (others => (others => '0'));   -- per cell: the two slewed levels
    signal r_d   : t_dline := (others => (others => '0'));   -- per cell: eighth-octaves of the water
    signal r_t   : t_tab   := (others => (others => '0'));   -- per level: rain, water loss
    signal r_rg  : t_ring  := (others => (others => '0'));   -- syncs
    signal r_dh  : t_dash  := f_dash_init;                   -- the drops' dash (read only)
    type t_ring32 is array (0 to 255) of std_logic_vector(31 downto 0);
    signal r_bx  : t_ring32 := (others => (others => '0'));  -- box tree delay: 8-pixel and 16-pixel sums, 8 back
    signal r_ab  : t_ring32 := (others => (others => '0'));  -- the cell stream from step A to step B, 8 back

    signal s_wq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_cq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_sq  : std_logic_vector(31 downto 0) := (others => '0');
    signal s_dq  : std_logic_vector(7 downto 0) := (others => '0');
    signal s_tq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_rgq : std_logic_vector(15 downto 0) := (others => '0');
    signal s_dhq : std_logic_vector(15 downto 0) := (others => '0');
    signal s_bxq : std_logic_vector(31 downto 0) := (others => '0');
    signal s_abq : std_logic_vector(31 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_w  : signal is true;
    attribute no_rw_check of r_c  : signal is true;
    attribute no_rw_check of r_s  : signal is true;
    attribute no_rw_check of r_d  : signal is true;
    attribute no_rw_check of r_t  : signal is true;
    attribute no_rw_check of r_rg : signal is true;
    attribute no_rw_check of r_bx : signal is true;
    attribute no_rw_check of r_ab : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_sd   : std_logic := '0';
    signal s_hs   : unsigned(2 downto 0) := "010";             -- half virtual units per pixel
    signal s_rs   : unsigned(9 downto 0) := to_unsigned(128, 10);   -- cell rows per line, Q.8
    signal s_sc   : unsigned(1 downto 0) := "00";              -- slew class
    signal s_slow : std_logic := '0';
    signal s_r50  : std_logic := '0';
    signal s_vsy  : unsigned(11 downto 0) := to_unsigned(256, 12);    -- virtual rows per line, Q.8
    signal s_vsx  : unsigned(2 downto 0) := "010";

    ---------------------------------------------------------------------------
    -- Input
    ---------------------------------------------------------------------------
    signal s1_y, s2_y : unsigned(9 downto 0) := (others => '0');
    signal s1_hs, s1_vs, s1_fn : std_logic := '1';
    signal s_av  : std_logic_vector(2 downto 1) := (others => '0');
    signal s_nav : unsigned(10 downto 0) := (others => '0');
    signal s_fld : std_logic := '0';
    signal s_wp  : unsigned(7 downto 0) := (others => '0');
    signal s_wcnt, s_wl : unsigned(11 downto 0) := (others => '0');
    signal s_ox  : unsigned(12 downto 0) := (others => '0');
    signal s_oy  : unsigned(18 downto 0) := (others => '0');
    signal s_o1, s_o2 : unsigned(11 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Generated avid
    ---------------------------------------------------------------------------
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_wm1 : unsigned(11 downto 0) := to_unsigned(1919, 12);
    signal s_gv  : std_logic_vector(29 downto 4) := (others => '0');

    ---------------------------------------------------------------------------
    -- Camera
    ---------------------------------------------------------------------------
    signal s_d3  : unsigned(9 downto 0) := (others => '0');
    signal s_glo : unsigned(13 downto 0) := (others => '0');
    signal s_ghi : unsigned(14 downto 0) := (others => '0');
    signal s_d5, s_d6 : unsigned(9 downto 0) := (others => '0');
    signal s_p1, s_p1a, s_p1b : unsigned(10 downto 0) := (others => '0');
    signal s_p2  : unsigned(11 downto 0) := (others => '0');
    type t_p2 is array (1 to 4) of unsigned(11 downto 0);
    signal s_p2d : t_p2 := (others => (others => '0'));
    signal s_p3  : unsigned(12 downto 0) := (others => '0');
    type t_p3 is array (8 to 13) of unsigned(12 downto 0);
    signal s_p3d : t_p3 := (others => (others => '0'));       -- 8 back from the block-RAM ring, then 9 .. 13
    signal s_p4  : unsigned(13 downto 0) := (others => '0');
    type t_p4 is array (8 to 16) of unsigned(13 downto 0);
    signal s_p4d : t_p4 := (others => (others => '0'));
    signal s_lvf, s_lvs : unsigned(13 downto 0) := (others => '0');
    signal s_vx  : unsigned(12 downto 0) := (others => '0');
    signal s_cc24, s_cc25, s_cc26, s_cc27, s_cc28, s_cc29 : unsigned(9 downto 0) := (others => '0');
    signal s_cf24, s_cf25, s_cf26, s_cf27, s_cf28, s_cf29 : std_logic := '0';
    signal s_cl25, s_cl26, s_cl27, s_cl28 : std_logic := '0';
    signal s_cmax : unsigned(9 downto 0) := to_unsigned(959, 10);
    signal s_nc   : unsigned(9 downto 0) := to_unsigned(959, 10);
    signal s_lfirst, s_lf27 : std_logic := '1';
    signal s_slf : std_logic_vector(31 downto 0) := (others => '0');
    signal s_lvf27 : unsigned(13 downto 0) := (others => '0');
    signal s_lvs27 : unsigned(17 downto 0) := (others => '0');
    signal s_uf  : unsigned(14 downto 0) := (others => '0');   -- fine difference + 2^14
    signal s_us  : unsigned(18 downto 0) := (others => '0');   -- coarse difference + 2^18
    signal s_sfo : unsigned(13 downto 0) := (others => '0');
    signal s_s2o : unsigned(17 downto 0) := (others => '0');
    signal s_sf28 : unsigned(13 downto 0) := (others => '0');
    signal s_s228, s_s2p : unsigned(17 downto 0) := (others => '0');
    signal s_e29 : signed(7 downto 0) := (others => '0');
    signal s_l829 : unsigned(7 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Controls
    ---------------------------------------------------------------------------
    type t_k7 is array (0 to 6) of unsigned(9 downto 0);
    signal s_hold : t_k7 := (others => (others => '0'));     -- deadband-held knobs (P12, K1 .. K6)
    signal s_gl   : t_k7 := (others => (others => '0'));     -- glided
    signal s_hn   : unsigned(9 downto 0) := (others => '0');
    signal s_first : std_logic := '1';
    signal s_vq   : unsigned(5 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_fc   : unsigned(9 downto 0) := (others => '0');
    signal s_pr   : unsigned(9 downto 0) := (others => '0');
    signal s_dens : unsigned(8 downto 0) := to_unsigned(16, 9);
    signal s_shr  : unsigned(8 downto 0) := (others => '0');
    signal s_shk  : unsigned(6 downto 0) := (others => '0');
    signal s_wd   : unsigned(7 downto 0) := (others => '0');
    signal s_gain : unsigned(8 downto 0) := (others => '0');
    signal s_t0   : unsigned(6 downto 0) := to_unsigned(24, 7);
    signal s_wo1  : unsigned(5 downto 0) := (others => '0');
    signal s_pw   : unsigned(9 downto 0) := (others => '0');
    signal s_t1, s_t2, s_t3 : unsigned(7 downto 0) := (others => '1');
    signal s_tw15 : unsigned(7 downto 0) := (others => '0');
    signal s_dpth : unsigned(8 downto 0) := (others => '0');
    signal s_spd  : unsigned(10 downto 0) := (others => '0');
    signal s_stp  : unsigned(12 downto 0) := (others => '0');
    signal s_ph   : unsigned(14 downto 0) := (others => '0');
    signal s_dp0  : unsigned(14 downto 0) := (others => '0');
    signal s_seek, s_shade, s_ink, s_water, s_osc : std_logic := '0';

    ---------------------------------------------------------------------------
    -- Rain table + per-line drops: one shared multiplier
    ---------------------------------------------------------------------------
    signal s_ti  : unsigned(8 downto 0) := (others => '1');
    signal s_tst : unsigned(3 downto 0) := (others => '0');
    signal s_tgo, s_tdn : std_logic := '0';
    signal s_ma, s_mb : unsigned(8 downto 0) := (others => '0');
    signal s_mlo : unsigned(12 downto 0) := (others => '0');
    signal s_mhi : unsigned(13 downto 0) := (others => '0');
    signal s_mp  : unsigned(17 downto 0) := (others => '0');
    signal s_sol : unsigned(7 downto 0) := (others => '0');
    signal s_tw  : unsigned(8 downto 0) := (others => '0');
    signal s_tsk : unsigned(6 downto 0) := (others => '0');
    signal s_twe : std_logic := '0';
    signal s_twa : unsigned(7 downto 0) := (others => '0');
    signal s_twd : std_logic_vector(15 downto 0) := (others => '0');
    signal s_lq  : std_logic_vector(6 downto 0) := (others => '0');
    signal s_lfa : std_logic := '0';
    signal s_dpa : unsigned(15 downto 0) := (others => '0');
    signal s_dpos : unsigned(14 downto 0) := (others => '0');
    signal s_dh  : unsigned(8 downto 0) := (others => '0');
    signal s_fn  : unsigned(8 downto 0) := to_unsigned(256, 9);
    signal s_fline : unsigned(8 downto 0) := to_unsigned(256, 9);

    ---------------------------------------------------------------------------
    -- Engine
    ---------------------------------------------------------------------------
    signal s_acc   : unsigned(7 downto 0) := (others => '0');
    signal s_rowac : unsigned(15 downto 0) := (others => '0');
    signal s_efirst, s_epf : std_logic := '1';
    signal s_erun  : std_logic := '0';
    signal s_etwo  : std_logic := '0';
    signal s_ek    : unsigned(10 downto 0) := (others => '0');
    signal s_wbb   : unsigned(15 downto 0) := (others => '0');
    signal s_dvalid : std_logic := '0';
    signal s_dval2  : std_logic := '0';                         -- the display line holds this field's water
    type t_fl is array (1 to 6) of std_logic_vector(2 downto 0);   -- valid, first, last
    signal s_pfl : t_fl := (others => (others => '0'));
    signal s_f2, s_f3, s_f4, s_f5, s_f6 : unsigned(15 downto 0) := (others => '0');
    signal s_e2, s_e3, s_e4, s_e5, s_e6 : signed(7 downto 0) := (others => '0');
    signal s_l82 : unsigned(7 downto 0) := (others => '0');
    signal s_rn4, s_rn5, s_rn6 : unsigned(7 downto 0) := (others => '0');
    signal s_sk4, s_sk5, s_sk6 : unsigned(6 downto 0) := (others => '0');

    type t_u16x2 is array (0 to 1) of unsigned(15 downto 0);
    type t_s8x2  is array (0 to 1) of signed(7 downto 0);
    type t_u8x2  is array (0 to 1) of unsigned(7 downto 0);
    type t_u7x2  is array (0 to 1) of unsigned(6 downto 0);
    type t_slx2  is array (0 to 1) of std_logic_vector(2 downto 0);
    signal i_f   : t_u16x2 := (others => (others => '0'));
    signal i_e   : t_s8x2  := (others => (others => '0'));
    signal i_rn  : t_u8x2  := (others => (others => '0'));
    signal i_sk  : t_u7x2  := (others => (others => '0'));
    signal i_fl  : t_slx2  := (others => (others => '0'));
    signal o_f   : t_u16x2 := (others => (others => '0'));
    signal o_fl  : t_slx2  := (others => (others => '0'));
    signal s_id  : std_logic_vector(1 downto 0) := "00";       -- identity step

    signal s_bst : std_logic_vector(8 downto 1) := (others => '0');

    signal s_wa, s_wa2, s_wa3 : unsigned(9 downto 0) := (others => '0');
    signal s_we1, s_we2, s_we3 : std_logic := '0';
    signal s_wf1 : unsigned(15 downto 0) := (others => '0');
    signal s_lp  : unsigned(3 downto 0) := (others => '0');
    signal s_lf2 : unsigned(15 downto 0) := (others => '0');
    signal s_lg3 : unsigned(6 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Display
    ---------------------------------------------------------------------------
    signal s_dx  : unsigned(12 downto 0) := (others => '0');
    signal s_ra  : unsigned(10 downto 0) := (others => '0');
    signal s_sh9, s_rv9 : std_logic := '0';
    type t_win is array (0 to 6) of unsigned(6 downto 0);
    signal s_win : t_win := (others => (others => '0'));
    type t_idx is array (0 to 6) of unsigned(4 downto 0);
    signal s_ix  : t_idx := (others => (others => '0'));
    signal s_en  : std_logic_vector(0 to 6) := (others => '0');
    type t_b8  is array (0 to 6) of unsigned(7 downto 0);
    signal s_bd  : t_b8 := (others => (others => '0'));
    signal s_m01, s_m23, s_m45, s_m6, s_ma3, s_mb3, s_lit : unsigned(7 downto 0) := (others => '0');
    type t_one is array (11 to 17) of unsigned(3 downto 0);
    signal s_one : t_one := (others => (others => '0'));
    signal s_blo : unsigned(11 downto 0) := (others => '0');
    signal s_bhi : unsigned(12 downto 0) := (others => '0');
    signal s_bdr : unsigned(7 downto 0) := (others => '0');
    signal s_yd18, s_yd19 : unsigned(9 downto 0) := (others => '0');
    signal s_cm  : unsigned(11 downto 0) := (others => '0');
    signal s_yi  : unsigned(9 downto 0) := (others => '0');
    signal s_cb19, s_cr19 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y20 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_cb20, s_cr20 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_qy, s_qy1, s_qy2 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_qb, s_qb1, s_qb2 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_qr, s_qr1, s_qr2 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_fy, s_fb, s_fr : unsigned(9 downto 0) := (others => '0');
    signal s_out : t_video_stream_yuv444_30b;

begin

    ---------------------------------------------------------------------------
    -- Timing class (from the timing ID only: field_n is tied high on every input)
    ---------------------------------------------------------------------------
    p_tid : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            s_vsy <= f_vstep_y(s_tid);
            case to_integer(unsigned(s_tid)) is
                when 0 | 8      => s_sd <= '1'; s_hs <= "100"; s_rs <= to_unsigned(512, 10); s_sc <= "11"; s_vsx <= "100";
                when 4 | 12     => s_sd <= '1'; s_hs <= "100"; s_rs <= to_unsigned(256, 10); s_sc <= "10"; s_vsx <= "100";
                when 1 | 2 | 10 => s_sd <= '0'; s_hs <= "010"; s_rs <= to_unsigned(256, 10); s_sc <= "10"; s_vsx <= "010";
                when 5 | 6 | 14 => s_sd <= '0'; s_hs <= "011"; s_rs <= to_unsigned(192, 10); s_sc <= "01"; s_vsx <= "011";
                when others     => s_sd <= '0'; s_hs <= "010"; s_rs <= to_unsigned(128, 10); s_sc <= "00"; s_vsx <= "010";
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 2 | 4 | 6 | 10 | 14 => s_slow <= '0'; s_r50 <= '0';   -- 60 fields
                when 1 | 5 | 8 | 12          => s_slow <= '0'; s_r50 <= '1';   -- 50
                when 11 | 3 | 9              => s_slow <= '1'; s_r50 <= '1';   -- 25, 24
                when others                  => s_slow <= '1'; s_r50 <= '0';   -- 30
            end case;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Input: latch, vertical blanking, line width, the Osc source
    ---------------------------------------------------------------------------
    p_in : process(clk)
        variable v_ls : std_logic;
        variable v_xp, v_yi, v_u1, v_u2 : unsigned(11 downto 0);
        variable v_t1 : unsigned(7 downto 0);
        variable v_t2 : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            -- c1
            s1_y  <= unsigned(data_in.y);
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            s_av(1) <= data_in.avid;
            s_av(2) <= s_av(1);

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

            -- the source's line width
            if s_av(1) = '1' then
                s_wcnt <= s_wcnt + 1;
            elsif s_wcnt /= 0 then
                s_wl   <= s_wcnt;
                s_wcnt <= (others => '0');
            end if;

            -- virtual coordinates (1080-line units) for the Osc source
            v_ls := data_in.avid and not s_av(1);
            if v_ls = '1' then
                s_ox <= (others => '0');
                if s_nav(10) = '1' then
                    s_oy <= (others => '0');
                else
                    s_oy <= s_oy + resize(s_vsy, 19);
                end if;
            else
                s_ox <= s_ox + resize(s_vsx, 13);
            end if;
            v_yi := resize(s_oy(18 downto 8), 12);
            s_o1 <= v_yi + resize(s_fc, 12);
            s_o2 <= v_yi - resize(s_fc & '0', 12);

            -- c2: the source. Osc = two sets of slow diagonal bands
            v_xp := s_ox(12 downto 1);
            v_u1 := v_xp + s_o1;
            v_u2 := v_xp - s_o2;
            if v_u1(8) = '1' then v_t1 := not v_u1(7 downto 0); else v_t1 := v_u1(7 downto 0); end if;
            if v_u2(7) = '1' then v_t2 := not v_u2(6 downto 0); else v_t2 := v_u2(6 downto 0); end if;
            if s_osc = '1' then
                s2_y <= to_unsigned(64, 10) + resize(v_t1 & '0', 10) + resize(v_t2 & '0', 10);
            else
                s2_y <= s1_y;
            end if;

            s_wp <= s_wp + 1;
        end if;
    end process;

    p_rg : process(clk)
    begin
        if rising_edge(clk) then
            r_rg(to_integer(s_wp)) <= "0000000000000" & s1_fn & s1_vs & s1_hs;
            s_rgq <= r_rg(to_integer(s_wp - C_RING));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Generated avid: starts 3 or 4 clocks after the source's, on the hsync ->
    -- avid parity the source usually has; ends on the source's measured width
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
            if s_fld = '1' and s_wl /= 0 then
                g_wm1 <= s_wl - 1;
            end if;
            s_gv(29 downto 5) <= s_gv(28 downto 4);
        end if;
    end process;
    s_gv(4) <= g_avid;

    ---------------------------------------------------------------------------
    -- Camera: gain, boxes of 16 and 32 (8 and 16 at SD), slews, the cost line
    ---------------------------------------------------------------------------
    p_cam : process(clk)
        variable v_y   : signed(10 downto 0);
        variable v_s   : unsigned(14 downto 0);
        variable v_vx  : unsigned(12 downto 0);
        variable v_fs  : std_logic;
        variable v_e   : signed(18 downto 0);
        variable v_f   : unsigned(14 downto 0);
        variable v_g   : unsigned(18 downto 0);
        variable v_fk  : signed(15 downto 0);
        variable v_gk  : signed(19 downto 0);
        variable v_kf  : natural range 0 to 8192;
        variable v_kg  : natural range 0 to 32768;
    begin
        if rising_edge(clk) then
            -- c3: above black, gated by the source's avid
            v_y := signed(resize(s2_y, 11)) - to_signed(64, 11);
            if s_av(2) = '0' or v_y(10) = '1' then
                s_d3 <= (others => '0');
            else
                s_d3 <= unsigned(v_y(9 downto 0));
            end if;
            -- c4, c5: x Camera
            s_glo <= f_umul(s_d3, s_gain(3 downto 0));
            s_ghi <= f_umul(s_d3, s_gain(8 downto 4));
            s_d5 <= resize(shift_right(resize(s_glo, 19) + shift_left(resize(s_ghi, 19), 4), 8), 10);
            -- c6 .. c10: the box tree
            s_d6 <= s_d5;
            s_p1 <= resize(s_d5, 11) + resize(s_d6, 11);
            s_p1a <= s_p1;
            s_p1b <= s_p1a;
            s_p2 <= resize(s_p1, 12) + resize(s_p1b, 12);
            s_p2d(1) <= s_p2;
            for i in 2 to 4 loop s_p2d(i) <= s_p2d(i - 1); end loop;
            s_p3 <= resize(s_p2, 13) + resize(s_p2d(4), 13);
            s_p3d(8) <= unsigned(s_bxq(12 downto 0));
            for i in 9 to 13 loop s_p3d(i) <= s_p3d(i - 1); end loop;
            s_p4 <= resize(s_p3, 14) + resize(s_p3d(8), 14);
            s_p4d(8) <= unsigned(s_bxq(29 downto 16));
            for i in 9 to 16 loop s_p4d(i) <= s_p4d(i - 1); end loop;
            -- c10: the two levels (Q.4) of the column that is at c26 when this is
            if s_sd = '1' then
                s_lvf <= s_p3d(13) & '0';
                s_lvs <= s_p4d(8);
            else
                s_lvf <= s_p4d(8);
                v_s := resize(s_p4, 15) + resize(s_p4d(16), 15);
                s_lvs <= v_s(14 downto 1);
            end if;

            -- c24: the camera's cell DDA (first pixel of each cell)
            v_fs := '0';
            v_vx := s_vx;
            if s_gv(23) = '1' then
                if s_gv(24) = '0' then
                    v_vx := (others => '0');
                    v_fs := '1';
                else
                    v_vx := s_vx + resize(s_hs, 13);
                    if v_vx(12 downto 2) /= s_vx(12 downto 2) then
                        v_fs := '1';
                    end if;
                end if;
            end if;
            s_vx   <= v_vx;
            s_cc24 <= v_vx(11 downto 2);
            s_cf24 <= v_fs;
            if v_fs = '1' then
                s_cmax <= v_vx(11 downto 2);
            end if;
            s_cc25 <= s_cc24; s_cf25 <= s_cf24;
            s_cc26 <= s_cc25; s_cf26 <= s_cf25;
            s_cc27 <= s_cc26; s_cf27 <= s_cf26;
            s_cc28 <= s_cc27; s_cf28 <= s_cf27;
            s_cc29 <= s_cc28; s_cf29 <= s_cf28;
            if s_cf24 = '1' and s_cc24 = 0 then s_cl25 <= '1'; else s_cl25 <= '0'; end if;
            s_cl26 <= s_cl25; s_cl27 <= s_cl26; s_cl28 <= s_cl27;
            if s_fld = '1' then
                s_nc <= s_cmax;
            end if;

            -- c26: this cell's slews (RAM read at c24)
            s_slf <= s_sq;
            -- c27: differences, offset by half their range (sign bit flipped) so the slew sums are unsigned
            s_lvf27 <= s_lvf;
            s_lvs27 <= s_lvs & "0000";
            s_sfo <= unsigned(s_slf(13 downto 0));
            s_s2o <= unsigned(s_slf(31 downto 14));
            v_fk := signed(resize(s_lvf, 16)) - signed(resize(unsigned(s_slf(13 downto 0)), 16));
            s_uf <= (not v_fk(14)) & unsigned(v_fk(13 downto 0));
            v_gk := signed(resize(s_lvs & "0000", 20)) - signed(resize(unsigned(s_slf(31 downto 14)), 20));
            s_us <= (not v_gk(18)) & unsigned(v_gk(17 downto 0));
            s_lf27 <= s_lfirst;
            -- c28: one pole down the screen, at the field rate's speed
            if s_lf27 = '1' then
                s_sf28 <= s_lvf27;
                s_s228 <= s_lvs27;
            else
                case s_sc is
                    when "00"   => v_f := shift_right(s_uf, 3);
                                   v_g := shift_right(s_us, 5);
                                   v_kf := 2048; v_kg := 8192;
                    when "01"   => v_f := shift_right(s_uf, 3) + shift_right(s_uf, 4);
                                   v_g := shift_right(s_us, 5) + shift_right(s_us, 6);
                                   v_kf := 3072; v_kg := 12288;
                    when "10"   => v_f := shift_right(s_uf, 2);
                                   v_g := shift_right(s_us, 4);
                                   v_kf := 4096; v_kg := 16384;
                    when others => v_f := shift_right(s_uf, 1);
                                   v_g := shift_right(s_us, 3);
                                   v_kf := 8192; v_kg := 32768;
                end case;
                v_fk := signed(resize(s_sfo, 16)) + signed(resize(v_f, 16)) - to_signed(v_kf, 16);
                v_gk := signed(resize(s_s2o, 20)) + signed(resize(v_g, 20)) - to_signed(v_kg, 20);
                s_sf28 <= unsigned(v_fk(13 downto 0));
                s_s228 <= unsigned(v_gk(17 downto 0));
            end if;
            -- c29: the coarse level's step from the cell on the left (half codes), the fine level
            if s_cf28 = '1' then
                if s_cl28 = '1' then
                    s_e29 <= (others => '0');
                else
                    v_e := shift_right(signed(resize(s_s228, 19)) - signed(resize(s_s2p, 19)), 7);
                    if v_e > 127 then
                        s_e29 <= to_signed(127, 8);
                    elsif v_e < -127 then
                        s_e29 <= to_signed(-127, 8);
                    else
                        s_e29 <= v_e(7 downto 0);
                    end if;
                end if;
                s_s2p <= s_s228;
            end if;
            s_l829 <= s_sf28(13 downto 6);
            -- the first line of a field loads the slews; cleared after its last cell
            if s_fld = '1' then
                s_lfirst <= '1';
            elsif s_gv(29) = '1' and s_gv(28) = '0' then
                s_lfirst <= '0';
            end if;
        end if;
    end process;

    -- the box tree's 8-back taps: written now, read 6 back, re-registered (8 clocks)
    p_bx : process(clk)
    begin
        if rising_edge(clk) then
            r_bx(to_integer(s_wp)) <= "00" & std_logic_vector(s_p4) & "000" & std_logic_vector(s_p3);
            s_bxq <= r_bx(to_integer(s_wp - 6));
        end if;
    end process;

    p_rs : process(clk)
    begin
        if rising_edge(clk) then
            if s_cf28 = '1' then
                r_s(to_integer(s_cc28)) <= std_logic_vector(s_s228) & std_logic_vector(s_sf28);
            end if;
            s_sq <= r_s(to_integer(s_cc24));
        end if;
    end process;

    p_rc : process(clk)
    begin
        if rising_edge(clk) then
            if s_cf29 = '1' then
                r_c(to_integer(s_cc29)) <= std_logic_vector(s_e29) & std_logic_vector(s_l829);
            end if;
            s_cq <= r_c(to_integer(s_ek(9 downto 0)));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Controls: once a field in vertical blanking, one small step a clock
    ---------------------------------------------------------------------------
    p_fld : process(clk)
        variable v_raw : unsigned(9 downto 0);
        variable v_d   : signed(10 downto 0);
        variable v_inc : signed(10 downto 0);
        variable v_g   : signed(10 downto 0);
        variable v_k   : unsigned(9 downto 0);
        variable v_a   : unsigned(10 downto 0);
        variable v_st  : unsigned(12 downto 0);
        variable v_p   : unsigned(15 downto 0);
    begin
        if rising_edge(clk) then
            if s_fld = '1' then
                s_vq <= to_unsigned(1, 6);
                s_sw <= registers_in(6)(4 downto 0);
                if s_slow = '1' then
                    s_fc <= s_fc + 2;
                else
                    s_fc <= s_fc + 1;
                end if;
            elsif s_vq /= 0 then
                if s_vq = 31 then
                    s_vq <= (others => '0');
                else
                    s_vq <= s_vq + 1;
                end if;
            end if;

            -- steps 1 .. 14: P12, K1 .. K6 in turn; a held value follows the knob once it is 4 counts away,
            -- the glided value eases 1/8 of the way each field and settles exactly; the first field loads both
            if s_vq >= 1 and s_vq <= 14 then
                if s_vq(0) = '1' then
                    case to_integer(s_vq(3 downto 1)) is
                        when 0      => v_raw := unsigned(registers_in(7));
                        when 1      => v_raw := unsigned(registers_in(0));
                        when 2      => v_raw := unsigned(registers_in(1));
                        when 3      => v_raw := unsigned(registers_in(2));
                        when 4      => v_raw := unsigned(registers_in(3));
                        when 5      => v_raw := unsigned(registers_in(4));
                        when others => v_raw := unsigned(registers_in(5));
                    end case;
                    if s_first = '1' or f_move(v_raw, s_hold(0)) then
                        s_hn <= v_raw;
                    else
                        s_hn <= s_hold(0);
                    end if;
                else
                    v_d := signed(resize(s_hn, 11)) - signed(resize(s_gl(0), 11));
                    v_inc := shift_right(v_d, 3);
                    if v_d > 0 and v_d < 8 then
                        v_inc := to_signed(1, 11);
                    end if;
                    v_g := signed(resize(s_gl(0), 11)) + v_inc;
                    for i in 0 to 5 loop
                        s_hold(i) <= s_hold(i + 1);
                        s_gl(i)   <= s_gl(i + 1);
                    end loop;
                    s_hold(6) <= s_hn;
                    if s_first = '1' then
                        s_gl(6) <= s_hn;
                    else
                        s_gl(6) <= unsigned(v_g(9 downto 0));
                    end if;
                end if;
            end if;
            if s_vq = 15 then
                s_first <= '0';
                s_seek  <= s_sw(1);
                s_shade <= s_sw(3);
                s_ink   <= s_sw(0);
                s_water <= s_sw(2);
                s_osc   <= s_sw(4);
            end if;

            -- step 16: the control values
            if s_vq = 16 then
                -- rain doubles every 171 counts of P12: 1 .. 88 (16 = one unit a cell, at 60 %)
                v_k := s_gl(0);
                s_pr <= to_unsigned(52, 10) + resize(v_k(9 downto 1), 10) + resize(v_k(9 downto 2), 10);
                v_k := s_gl(1);
                v_a := resize(v_k(9 downto 1), 11) + resize(v_k(9 downto 3), 11);
                if v_a > 256 then
                    s_shr <= to_unsigned(256, 9);
                else
                    s_shr <= v_a(8 downto 0);
                end if;
                s_shk <= v_k(9 downto 3);
                -- Wander: 6 .. 63, doubling every 293 counts
                v_k := s_gl(2);
                s_pw  <= to_unsigned(320, 10) + resize(v_k(9 downto 2), 10) + resize(v_k(9 downto 3), 10)
                         + resize(v_k(9 downto 4), 10);
                v_k := s_gl(3);
                -- the first lit level: 45 .. 91 eighth-octaves of the water
                s_t0 <= to_unsigned(45, 7) + resize(v_k(9 downto 5), 7) + resize(v_k(9 downto 6), 7);
                -- Width: a cell's water lights the cells beside it from t0 + 60 .. t0 + 29, each further cell 12 more
                v_k := s_gl(4);
                s_wo1 <= to_unsigned(60, 6) - resize(v_k(9 downto 5), 6);
                v_k := s_gl(5);
                if v_k(9 downto 7) /= "000" then
                    s_dpth <= to_unsigned(256, 9);
                else
                    s_dpth <= resize(v_k(6 downto 0) & '0', 9);
                end if;
                s_spd <= v_k & '0';
                v_k := s_gl(6);
                s_gain <= resize(v_k(9 downto 2), 9) + resize(v_k(9 downto 9), 9);
            end if;
            -- step 17
            if s_vq = 17 then
                s_dens <= resize(f_exp(s_pr), 9);
                s_wd   <= f_exp(s_pw);
                s_t1   <= resize(s_t0, 8) + resize(s_wo1, 8);
                s_tw15 <= resize(s_t0, 8) + to_unsigned(49, 8);
                -- the drops' step per field: x 1 at 60, x 1.25 at 50, x 2 at 30, x 2.5 at 25 / 24
                if s_slow = '1' then
                    v_st := resize(s_spd & '0', 13);
                else
                    v_st := resize(s_spd, 13);
                end if;
                if s_r50 = '1' then
                    s_stp <= v_st + resize(v_st(12 downto 2), 13);
                else
                    s_stp <= v_st;
                end if;
            end if;
            -- step 18
            if s_vq = 18 then
                s_t2 <= s_t1 + 12;
                v_p := resize(s_ph, 16) + resize(s_stp, 16);
                if v_p >= 24576 then
                    s_ph <= resize(v_p - 24576, 15);
                else
                    s_ph <= v_p(14 downto 0);
                end if;
            end if;
            -- step 19
            if s_vq = 19 then
                s_t3 <= s_t2 + 12;
                if s_ph = 0 then
                    s_dp0 <= (others => '0');
                else
                    s_dp0 <= to_unsigned(24576, 15) - s_ph;
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Rain table (refilled once a field) and the drops' factor for each line,
    -- on one shared multiplier: the product of operands set in step n is read in step n + 3
    ---------------------------------------------------------------------------
    p_seq : process(clk)
        variable v_u6 : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            s_mlo <= f_umul(s_ma, s_mb(3 downto 0));
            s_mhi <= f_umul(s_ma, s_mb(8 downto 4));
            s_mp  <= resize(s_mlo, 18) + shift_left(resize(s_mhi, 18), 4);
            s_twe <= '0';
            s_tgo <= '0';
            s_tdn <= '0';
            if s_vq = 24 then
                s_tgo <= '1';
            end if;

            -- per level: solid = clamp(6 (L8 - 76)), rain = dens (1 - solid shr) [x shading], loss = solid shk
            if s_tgo = '1' then
                s_ti  <= (others => '0');
                s_tst <= (others => '0');
            elsif s_ti(8) = '0' then
                if s_tst = 11 then
                    s_tst <= (others => '0');
                    s_ti  <= s_ti + 1;
                    if s_ti(7 downto 0) = 255 then
                        s_tdn <= '1';
                    end if;
                else
                    s_tst <= s_tst + 1;
                end if;
                case to_integer(s_tst) is
                    when 0 =>
                        v_u6 := shift_left(resize(s_ti(7 downto 0), 11), 2) + shift_left(resize(s_ti(7 downto 0), 11), 1);
                        if v_u6 < 456 then
                            s_sol <= (others => '0');
                        elsif v_u6 > 711 then
                            s_sol <= (others => '1');
                        else
                            s_sol <= resize(v_u6 - 456, 8);
                        end if;
                    when 1 =>
                        s_ma <= '0' & s_sol;
                        s_mb <= s_shr;
                    when 2 =>
                        s_ma <= '0' & s_sol;
                        s_mb <= "00" & s_shk;
                    when 4 =>
                        s_tw <= to_unsigned(256, 9) - resize(s_mp(15 downto 8), 9);
                    when 5 =>
                        s_tsk <= s_mp(14 downto 8);
                        s_ma <= s_tw;
                        s_mb <= s_dens;
                    when 8 =>
                        s_ma <= s_mp(16 downto 8);
                        if s_shade = '0' then
                            s_mb <= to_unsigned(256, 9);
                        elsif s_ti(7) = '1' or s_ti(6 downto 0) >= 120 then
                            s_mb <= to_unsigned(16, 9);
                        else
                            s_mb <= to_unsigned(256, 9) - resize(s_ti(6 downto 0) & '0', 9);
                        end if;
                    when 11 =>
                        s_twe <= '1';
                        s_twa <= s_ti(7 downto 0);
                        s_twd <= std_logic_vector(s_mp(15 downto 8)) & '0' & std_logic_vector(s_tsk);
                    when others =>
                        null;
                end case;
            end if;

            -- the drops: the dash factor of the next line (after each line, and for the first line once the table is done)
            s_lq <= s_lq(5 downto 0) & '0';
            s_lfa <= '0';
            if s_gv(4) = '0' and s_gv(5) = '1' then
                s_lq(0) <= '1';
                s_lfa   <= '1';
                s_dpa   <= resize(s_dpos, 16) + resize(s_vsy, 16);
            elsif s_tdn = '1' then
                s_lq(0) <= '1';
            end if;
            if s_vq = 22 then
                s_dpos <= s_dp0;
            elsif s_lq(0) = '1' and s_lfa = '1' then
                if s_dpa >= 24576 then
                    s_dpos <= resize(s_dpa - 24576, 15);
                else
                    s_dpos <= s_dpa(14 downto 0);
                end if;
            end if;
            s_dhq <= r_dh(to_integer(s_dpos(14 downto 8)));
            s_dh  <= unsigned(s_dhq(8 downto 0));
            if s_lq(3) = '1' then
                s_ma <= s_dpth;
                s_mb <= to_unsigned(256, 9) - s_dh;
            end if;
            if s_lq(6) = '1' then
                s_fn <= to_unsigned(256, 9) - s_mp(16 downto 8);
            end if;
            if s_gv(4) = '1' and s_gv(5) = '0' then
                s_fline <= s_fn;
            end if;
        end if;
    end process;

    p_rt : process(clk)
    begin
        if rising_edge(clk) then
            if s_twe = '1' then
                r_t(to_integer(s_twa)) <= s_twd;
            end if;
            s_tq <= r_t(to_integer(s_l82));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Engine: at the end of each line, the rows of the next line (0, 1 or 2), one cell a clock
    ---------------------------------------------------------------------------
    p_eng : process(clk)
        variable v_a : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            if s_fld = '1' then
                s_acc    <= (others => '0');
                s_rowac  <= (others => '0');
                s_efirst <= '1';
                s_dvalid <= '0';
                s_erun   <= '0';
            elsif s_gv(4) = '0' and s_gv(5) = '1' then
                v_a := resize(s_acc, 10) + s_rs;
                s_acc <= v_a(7 downto 0);
                if v_a(9 downto 8) /= "00" then
                    s_erun   <= '1';
                    s_ek     <= (others => '0');
                    s_etwo   <= v_a(9);
                    s_epf    <= s_efirst;
                    s_efirst <= '0';
                    s_dvalid <= '1';
                    if v_a(9) = '1' then
                        s_wbb   <= s_rowac + x"6EC1";
                        s_rowac <= s_rowac + x"DD82";
                    else
                        s_wbb   <= s_rowac;
                        s_rowac <= s_rowac + x"6EC1";
                    end if;
                end if;
            elsif s_erun = '1' then
                s_ek <= s_ek + 1;
                if s_ek = resize(s_nc, 11) + 2 then
                    s_erun <= '0';
                end if;
            end if;
            -- P1 flags of the cell whose address s_ek held (valid, first, last)
            if s_erun = '1' and s_ek <= resize(s_nc, 11) then s_pfl(1)(2) <= '1'; else s_pfl(1)(2) <= '0'; end if;
            if s_erun = '1' and s_ek = 0 then s_pfl(1)(1) <= '1'; else s_pfl(1)(1) <= '0'; end if;
            if s_erun = '1' and s_ek = resize(s_nc, 11) then s_pfl(1)(0) <= '1'; else s_pfl(1)(0) <= '0'; end if;
            for i in 2 to 6 loop s_pfl(i) <= s_pfl(i - 1); end loop;
            -- P2: the water above (16 on the field's first row) and the cell's camera word
            if s_pfl(1)(2) = '0' then
                s_f2 <= (others => '0');
            elsif s_epf = '1' then
                s_f2 <= to_unsigned(16, 16);
            else
                s_f2 <= unsigned(s_wq);
            end if;
            s_e2  <= signed(s_cq(15 downto 8));
            s_l82 <= unsigned(s_cq(7 downto 0));
            -- P3: Seek runs the water toward the bright side
            if s_seek = '1' then
                s_e3 <= -s_e2;
            else
                s_e3 <= s_e2;
            end if;
            s_f3 <= s_f2; s_f4 <= s_f3; s_f5 <= s_f4; s_f6 <= s_f5;
            s_e4 <= s_e3; s_e5 <= s_e4; s_e6 <= s_e5;
            -- P4: the table's rain and loss for this level
            s_rn4 <= unsigned(s_tq(15 downto 8));
            s_sk4 <= unsigned(s_tq(6 downto 0));
            s_rn5 <= s_rn4; s_rn6 <= s_rn5;
            s_sk5 <= s_sk4; s_sk6 <= s_sk5;
        end if;
    end process;

    p_rw : process(clk)
    begin
        if rising_edge(clk) then
            if s_we1 = '1' then
                r_w(to_integer(s_wa)) <= std_logic_vector(s_wf1);
            end if;
            s_wq <= r_w(to_integer(s_ek(9 downto 0)));
        end if;
    end process;

    -- the step inputs: A from the stream at P6, B from A's output and the stream 8 clocks on.
    -- With one step a line A passes the water through unchanged and B is the step.
    p_sin : process(clk)
    begin
        if rising_edge(clk) then
            s_id(0) <= not s_etwo;
            s_id(1) <= '0';
            -- the stream for step B: written now, read 7 back (8 clocks)
            r_ab(to_integer(s_wp)) <= "000000" & s_pfl(6) & std_logic_vector(s_sk6) & std_logic_vector(s_rn6)
                                      & std_logic_vector(s_e6);
            s_abq <= r_ab(to_integer(s_wp - 7));
            -- step B's hash starts 8 clocks after step A's
            if s_gv(4) = '0' and s_gv(5) = '1' then
                s_bst(1) <= '1';
            else
                s_bst(1) <= '0';
            end if;
            s_bst(8 downto 2) <= s_bst(7 downto 1);
        end if;
    end process;
    i_f(0)  <= s_f6;
    i_e(0)  <= s_e6;
    i_rn(0) <= s_rn6 when s_etwo = '1' else (others => '0');
    i_sk(0) <= s_sk6;
    i_fl(0) <= s_pfl(6);
    i_f(1)  <= o_f(0) when s_abq(25) = '1' else (others => '0');   -- water off the screen's sides is gone
    i_e(1)  <= signed(s_abq(7 downto 0));
    i_rn(1) <= unsigned(s_abq(15 downto 8));
    i_sk(1) <= unsigned(s_abq(22 downto 16));
    i_fl(1) <= s_abq(25 downto 23);

    g_step : for g in 0 to 1 generate
        signal h_w   : unsigned(15 downto 0) := (others => '0');
        signal h_x1, h_x2, h_x4, h_x6 : unsigned(15 downto 0) := (others => '0');
        signal h_lo, h_hi : unsigned(11 downto 0) := (others => '0');
        signal h_nz  : unsigned(7 downto 0) := (others => '0');
        signal w_e1, w_e0 : signed(7 downto 0) := (others => '0');
        signal w_n2, w_n1, w_n0 : unsigned(7 downto 0) := (others => '0');
        signal w_f1, w_f0 : unsigned(15 downto 0) := (others => '0');
        signal w_k1, w_k0 : unsigned(6 downto 0) := (others => '0');
        signal w_r1, w_r0, w_r2, w_r3, w_r4, w_r5 : unsigned(7 downto 0) := (others => '0');
        signal w_fl1, w_fl0 : std_logic_vector(2 downto 0) := (others => '0');
        signal s_a, s_b : signed(10 downto 0) := (others => '0');
        signal s_plo : unsigned(19 downto 0) := (others => '0');
        signal s_phi : unsigned(18 downto 0) := (others => '0');
        signal s_fk2, s_fk3 : unsigned(15 downto 0) := (others => '0');
        signal s_go3, s_go4, s_go5, s_go6 : std_logic_vector(1 downto 0) := "00";
        signal s_pr3 : unsigned(15 downto 0) := (others => '0');
        signal s_g4, s_g5, s_g6 : unsigned(15 downto 0) := (others => '0');
        signal s_s1, s_s2 : unsigned(17 downto 0) := (others => '0');
        signal s_fl2, s_fl3, s_fl4, s_fl4d, s_fl5 : std_logic_vector(2 downto 0) := (others => '0');
        signal s_fo  : unsigned(15 downto 0) := (others => '0');
        signal s_flo : std_logic_vector(2 downto 0) := (others => '0');
    begin
        p_st : process(clk)
            variable v_x : unsigned(15 downto 0);
            variable v_lt, v_rt : boolean;
            variable v_t : unsigned(17 downto 0);
        begin
            if rising_edge(clk) then
                -- the hash of the cell entering this step 6 clocks from now: a Weyl sequence of column and row,
                -- three xor-shift / multiply-add rounds, x Wander
                if g = 0 then
                    if s_gv(4) = '0' and s_gv(5) = '1' then
                        h_w <= s_rowac;
                    else
                        h_w <= h_w + x"BFCB";
                    end if;
                else
                    if s_bst(8) = '1' then
                        h_w <= s_wbb;
                    else
                        h_w <= h_w + x"BFCB";
                    end if;
                end if;
                h_x1 <= h_w xor shift_right(h_w, 7);
                h_x2 <= h_x1 + shift_left(h_x1, 5);
                v_x  := h_x2 xor shift_right(h_x2, 8);
                h_x4 <= v_x + shift_left(v_x, 3);
                v_x  := h_x4 xor shift_right(h_x4, 6);
                h_x6 <= v_x + shift_left(v_x, 4);
                h_lo <= f_umul(h_x6(15 downto 8), s_wd(3 downto 0));
                h_hi <= f_umul(h_x6(15 downto 8), s_wd(7 downto 4));
                v_x  := resize(h_lo, 16) + shift_left(resize(h_hi, 16), 4);
                h_nz <= v_x(15 downto 8);

                -- S1: the window (centre j = the cell before the newest)
                w_e1 <= i_e(g);  w_e0 <= w_e1;
                w_n2 <= h_nz;    w_n1 <= w_n2; w_n0 <= w_n1;
                w_f1 <= i_f(g);  w_f0 <= w_f1;
                w_k1 <= i_sk(g); w_k0 <= w_k1;
                w_r1 <= i_rn(g); w_r0 <= w_r1;
                w_fl1 <= i_fl(g); w_fl0 <= w_fl1;
                -- S2: the costs of the left and right cells against the centre (the screen's edges drain:
                -- off the side counts as a step down of 2); the water it keeps
                if w_fl0(1) = '1' then
                    s_a <= to_signed(-2, 11);
                else
                    s_a <= -resize(w_e0, 11) + signed(resize(w_n0, 11)) - signed(resize(w_n1, 11));
                end if;
                if w_fl0(0) = '1' then
                    s_b <= to_signed(-2, 11);
                else
                    s_b <= resize(w_e1, 11) + signed(resize(w_n2, 11)) - signed(resize(w_n1, 11));
                end if;
                s_plo <= f_umul(w_f0, w_k0(3 downto 0));
                s_phi <= f_umul(w_f0, w_k0(6 downto 4));
                if s_id(g) = '1' then
                    s_fk2 <= w_f0;
                else
                    s_fk2 <= w_f0 - shift_right(w_f0, 7);
                end if;
                s_fl2 <= w_fl0;
                w_r2 <= w_r0;
                -- S3: where the water goes ("00" down, "01" right, "10" left)
                v_lt := s_a < -1 and s_a <= s_b;
                v_rt := s_b < -1 and not v_lt;
                if s_id(g) = '1' then
                    s_go3 <= "00";
                elsif v_lt then
                    s_go3 <= "10";
                elsif v_rt then
                    s_go3 <= "01";
                else
                    s_go3 <= "00";
                end if;
                if s_id(g) = '1' then
                    s_pr3 <= (others => '0');
                else
                    s_pr3 <= resize(shift_right(resize(s_plo, 24) + shift_left(resize(s_phi, 24), 4), 8), 16);
                end if;
                s_fk3 <= s_fk2;
                s_fl3 <= s_fl2;
                w_r3 <= w_r2;
                -- S4: the water kept
                s_g4  <= s_fk3 - s_pr3;
                s_go4 <= s_go3;
                s_fl4 <= s_fl3;
                w_r4 <= w_r3;
                -- S5: the lower cell c = j - 1 takes its rain and what is handed to it
                s_g5 <= s_g4; s_g6 <= s_g5;
                s_go5 <= s_go4; s_go6 <= s_go5;
                v_t := (others => '0');
                if s_go6 = "01" then v_t := resize(s_g6, 18); end if;
                if s_go5 = "00" then v_t := v_t + resize(s_g5, 18); end if;
                s_s1 <= v_t;
                w_r5 <= w_r4;
                v_t := resize(w_r5, 18);
                if s_go4 = "10" then v_t := v_t + resize(s_g4, 18); end if;
                s_s2 <= v_t;
                s_fl4d <= s_fl4;
                s_fl5 <= s_fl4d;
                -- S6: saturate
                v_t := s_s1 + s_s2;
                if v_t(17 downto 16) /= "00" then
                    s_fo <= (others => '1');
                else
                    s_fo <= v_t(15 downto 0);
                end if;
                s_flo <= s_fl5;
            end if;
        end process;
        o_f(g)  <= s_fo;
        o_fl(g) <= s_flo;
    end generate;

    ---------------------------------------------------------------------------
    -- Write-back: the water line, and its eighth-octaves for the display
    ---------------------------------------------------------------------------
    p_wb : process(clk)
        variable v_p : unsigned(3 downto 0);
        variable v_m : unsigned(2 downto 0);
    begin
        if rising_edge(clk) then
            s_we1 <= o_fl(1)(2);
            s_wf1 <= o_f(1);
            if o_fl(1)(1) = '1' then
                s_wa <= (others => '0');
            elsif s_we1 = '1' then
                s_wa <= s_wa + 1;
            end if;
            -- the leading one
            v_p := (others => '0');
            for b in 1 to 15 loop
                if s_wf1(b) = '1' then v_p := to_unsigned(b, 4); end if;
            end loop;
            s_lp  <= v_p;
            s_lf2 <= s_wf1;
            s_we2 <= s_we1;
            s_wa2 <= s_wa;
            -- and the three bits after it
            v_m := (others => '0');
            for b in 3 to 15 loop
                if s_lp = b then v_m := s_lf2(b - 1 downto b - 3); end if;
            end loop;
            if s_lp = 2 then v_m := s_lf2(1 downto 0) & '0'; end if;
            if s_lp = 1 then v_m := s_lf2(0) & "00"; end if;
            if s_lp = 0 then
                s_lg3 <= (others => '0');
            else
                s_lg3 <= s_lp & v_m;
            end if;
            s_we3 <= s_we2;
            s_wa3 <= s_wa2;
        end if;
    end process;

    p_rd : process(clk)
    begin
        if rising_edge(clk) then
            if s_we3 = '1' then
                r_d(to_integer(s_wa3)) <= '0' & std_logic_vector(s_lg3);
            end if;
            s_dq <= r_d(to_integer(s_ra(9 downto 0)));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Display: a 7-cell window of the display line (generated column x = source pixel x)
    ---------------------------------------------------------------------------
    p_disp : process(clk)
        variable v_dx  : unsigned(12 downto 0);
        variable v_ch  : std_logic;
        variable v_pre : std_logic;
        variable v_w   : unsigned(6 downto 0);
        variable v_df  : signed(8 downto 0);
        variable v_on  : signed(8 downto 0);
        variable v_t   : unsigned(7 downto 0);
        variable v_b   : unsigned(15 downto 0);
        variable v_yd  : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            -- c8: the display DDA; the window is pre-loaded with cells 0 .. 3 while pixels 0 .. 3 are at c4 .. c7,
            -- then each new cell reads the cell 4 to its right
            v_ch := '0';
            v_dx := s_dx;
            if s_gv(8) = '1' then
                if s_gv(9) = '0' then
                    v_dx := (others => '0');
                else
                    v_dx := s_dx + resize(s_hs, 13);
                    if v_dx(12 downto 2) /= s_dx(12 downto 2) then
                        v_ch := '1';
                    end if;
                end if;
            end if;
            s_dx <= v_dx;
            v_pre := s_gv(4) and not s_gv(8);
            if s_gv(4) = '0' and s_gv(8) = '0' then
                s_ra <= (others => '0');
            elsif v_pre = '1' or v_ch = '1' then
                s_ra <= s_ra + 1;
            end if;
            s_sh9 <= v_pre or v_ch;
            if s_ra <= resize(s_nc, 11) and s_dval2 = '1' then s_rv9 <= '1'; else s_rv9 <= '0'; end if;
            -- the display starts reading the new field's water on the line after its first pass
            if s_fld = '1' then
                s_dval2 <= '0';
            elsif s_gv(10) = '0' and s_gv(11) = '1' then
                s_dval2 <= s_dvalid;
            end if;

            -- c9: shift the window
            if s_sh9 = '1' then
                for i in 0 to 5 loop s_win(i) <= s_win(i + 1); end loop;
                if s_rv9 = '1' then
                    s_win(6) <= unsigned(s_dq(6 downto 0));
                else
                    s_win(6) <= (others => '0');
                end if;
            elsif s_gv(9) = '0' then
                s_win <= (others => (others => '0'));
            end if;

            -- c10: each cell's brightness index, and whether its water reaches this pixel (Width)
            for i in 0 to 6 loop
                v_w := s_win(i);
                v_df := signed(resize(v_w, 9)) - signed(resize(s_t0, 9));
                if v_df < 0 then
                    s_ix(i) <= (others => '0');
                elsif v_df > 31 then
                    s_ix(i) <= (others => '1');
                else
                    s_ix(i) <= unsigned(v_df(4 downto 0));
                end if;
            end loop;
            if resize(s_win(0), 8) >= s_t3 then s_en(0) <= '1'; else s_en(0) <= '0'; end if;
            if resize(s_win(1), 8) >= s_t2 then s_en(1) <= '1'; else s_en(1) <= '0'; end if;
            if resize(s_win(2), 8) >= s_t1 then s_en(2) <= '1'; else s_en(2) <= '0'; end if;
            s_en(3) <= '1';
            if resize(s_win(4), 8) >= s_t1 then s_en(4) <= '1'; else s_en(4) <= '0'; end if;
            if resize(s_win(5), 8) >= s_t2 then s_en(5) <= '1'; else s_en(5) <= '0'; end if;
            if resize(s_win(6), 8) >= s_t3 then s_en(6) <= '1'; else s_en(6) <= '0'; end if;
            -- Water: how much of the colour this cell's water takes (the biggest rivers whiten)
            v_on := signed(resize(s_tw15, 9)) - signed(resize(s_win(3), 9));
            if v_on < 0 then
                s_one(11) <= (others => '0');
            elsif v_on > 15 then
                s_one(11) <= (others => '1');
            else
                s_one(11) <= unsigned(v_on(3 downto 0));
            end if;
            for i in 12 to 17 loop s_one(i) <= s_one(i - 1); end loop;

            -- c11: brightness
            for i in 0 to 6 loop
                if s_en(i) = '1' then
                    s_bd(i) <= f_ramp(s_ix(i));
                else
                    s_bd(i) <= (others => '0');
                end if;
            end loop;
            -- c12 .. c14: the brightest
            if s_bd(0) > s_bd(1) then s_m01 <= s_bd(0); else s_m01 <= s_bd(1); end if;
            if s_bd(2) > s_bd(3) then s_m23 <= s_bd(2); else s_m23 <= s_bd(3); end if;
            if s_bd(4) > s_bd(5) then s_m45 <= s_bd(4); else s_m45 <= s_bd(5); end if;
            s_m6 <= s_bd(6);
            if s_m01 > s_m23 then s_ma3 <= s_m01; else s_ma3 <= s_m23; end if;
            if s_m45 > s_m6 then s_mb3 <= s_m45; else s_mb3 <= s_m6; end if;
            if s_ma3 > s_mb3 then s_lit <= s_ma3; else s_lit <= s_mb3; end if;

            -- c15, c16: x the drops' factor of this line
            s_blo <= f_umul(s_lit, s_fline(3 downto 0));
            s_bhi <= f_umul(s_lit, s_fline(8 downto 4));
            v_b := resize(s_blo, 16) + shift_left(resize(s_bhi, 16), 4);
            s_bdr <= v_b(15 downto 8);

            -- c17: luma 0 .. 700, the colour's weight
            s_yd18 <= resize(s_bdr & '0', 10) + resize(s_bdr(7 downto 1), 10) + resize(s_bdr(7 downto 2), 10);
            s_cm <= f_umul(s_bdr, s_one(17));

            -- c18: Ink's darkening; the Water colour
            v_yd := s_yd18;
            s_yi <= v_yd - resize(v_yd(9 downto 4), 10) - resize(v_yd(9 downto 5), 10);
            s_yd19 <= v_yd;
            if s_water = '1' then
                s_cb19 <= to_unsigned(512, 10) + resize(s_cm(11 downto 5), 10);
                s_cr19 <= to_unsigned(512, 10) - resize(s_cm(11 downto 5), 10) - resize(s_cm(11 downto 7), 10);
            else
                s_cb19 <= to_unsigned(512, 10);
                s_cr19 <= to_unsigned(512, 10);
            end if;

            -- c19: Glow (light on black) or Ink (dark on paper)
            if s_ink = '1' then
                s_y20 <= to_unsigned(700, 10) - s_yi;
            else
                s_y20 <= to_unsigned(64, 10) + s_yd19;
            end if;
            s_cb20 <= s_cb19;
            s_cr20 <= s_cr19;

            -- c20: neutral outside the generated avid, so the filter's ends see black
            if s_gv(20) = '1' then
                s_qy <= s_y20;
                s_qb <= s_cb20;
                s_qr <= s_cr20;
            else
                s_qy <= to_unsigned(64, 10);
                s_qb <= to_unsigned(512, 10);
                s_qr <= to_unsigned(512, 10);
            end if;
            -- c21, c22: [1 2 1] on Y, U and V
            s_qy1 <= s_qy; s_qy2 <= s_qy1;
            s_qb1 <= s_qb; s_qb2 <= s_qb1;
            s_qr1 <= s_qr; s_qr2 <= s_qr1;
            s_fy <= resize(shift_right(resize(s_qy2, 12) + resize(s_qy1 & '0', 12) + resize(s_qy, 12) + 2, 2), 10);
            s_fb <= resize(shift_right(resize(s_qb2, 12) + resize(s_qb1 & '0', 12) + resize(s_qb, 12) + 2, 2), 10);
            s_fr <= resize(shift_right(resize(s_qr2, 12) + resize(s_qr1 & '0', 12) + resize(s_qr, 12) + 2, 2), 10);

            -- c23: the gate (the U port carries Cr on the hardware)
            if s_gv(23) = '1' then
                s_out.y <= std_logic_vector(s_fy);
                s_out.u <= std_logic_vector(s_fr);
                s_out.v <= std_logic_vector(s_fb);
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= s_gv(23);
            s_out.hsync_n <= s_rgq(0);
            s_out.vsync_n <= s_rgq(1);
            s_out.field_n <= s_rgq(2);
        end if;
    end process;

    data_out <= s_out;

end architecture;
