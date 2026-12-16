-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Blocks
-- Author:              czartroniks
--
-- A mosaic with every block raised by its brightness: each cell of the
-- picture is a square column seen from the front and a little above, its top
-- in the cell's colour and its front in shade, nearer columns covering the
-- ones behind.
--
-- Engine:
--   store    last field's picture as cells (16 pixels square at 1080p):
--            6-bit luma per cell, 6-bit U and V per 2 x 2 cells, in block
--            RAM. A cell's mean is a sum along the line (a power-of-two
--            window of the cell), then a column sum over the cell's lines;
--            camera strength is applied to the means; a row is written on
--            its last line
--   pass     once a line (started at the line before): for every column,
--            the eight cells from seven rows below up to the pixel's own row
--            are read nearest first; a cell of height h, k rows below,
--            covers the line when h >= k x cell - line in row. The first
--            that does is the block seen there: its top when the line is in
--            the top's rows, else its front. Height = (luma ^ 1.3 - Floor)
--            x Height + a travelling sine (Wave)
--   shade    the block's colour x a factor (top 1.12, a darker line at the
--            top's lower edge, front = Shade + a ramp from the base up),
--            chroma by the same factor; into a line memory (two banks)
--   screen   the line memory per pixel, a darker right edge on every block,
--            optional windows on the fronts, [1 2 1] on Y, U and V, blanked
--            outside a generated avid (parity-locked start)
--
-- Latency: 12 clocks in every mode. processing_delay_clks = 12.
--
-- Register map:
--   registers_in(0)    K1 Size    cell size, 8 steps (16 .. 64 pixels at 1080p)
--   registers_in(1)    K2 Shade   how dark the fronts are
--   registers_in(2)    K3 Floor   brightness below which blocks stay flat
--   registers_in(3)    K4 Wave    a travelling wave in the heights
--   registers_in(4)    K5 Paint   natural / vivid / mono / heat / neon / gold / ice / night
--   registers_in(5)    K6 Video   camera strength
--   registers_in(6)(0) S7  Raise  Bright / Dark
--   registers_in(6)(1) S8  Hold   Live / Frozen
--   registers_in(6)(2) S9  Edges  On / Off
--   registers_in(6)(3) S10 Fronts Plain / Windows
--   registers_in(6)(4) S11 Source Video / Osc
--   registers_in(7)    P12 Height the height of a white block, 0.3 .. 5.4 cells
--   registers_in(8)    timing ID (3 downto 0)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture blocks of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 12;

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
    -- Tables
    --   C_SZ   per timing class (3 bits) & Size step (3 bits): cell width - 1
    --          (6) & cell height - 1 (6) & log2 window width (3) & log2
    --          window height (3)
    --   C_GAM  255 x (luma / 63) ^ 1.3
    --   C_SIN  63 x sine, 64 steps
    --   C_PAL  paint: per mode (3 bits) & luma step (5 bits), U (8) & V (8)
    ---------------------------------------------------------------------------
    type t_sz is array (0 to 63) of natural;
    constant C_SZ : t_sz := (
        62436, 79076, 95716, 112356, 129005, 162285, 195565, 262134,
        61923, 78435, 94947, 111459, 127980, 161004, 194028, 260085,
        41627, 49947, 62436, 74916, 83236, 108196, 129005, 174765,
        28890, 37082, 45338, 53594, 61858, 78371, 94883, 127851,
        29082, 37403, 45723, 53979, 62307, 78948, 95524, 128748,
        28890, 37146, 45402, 53658, 61987, 78499, 95011, 128044,
        29211, 37531, 45851, 54171, 62500, 79140, 95844, 129133,
        62436, 62436, 62436, 62436, 62436, 62436, 62436, 62436);
    type t_gam is array (0 to 63) of natural range 0 to 255;
    constant C_GAM : t_gam := (
        0, 1, 3, 5, 7, 9, 12, 15, 17, 20, 23, 26, 30, 33, 36, 39,
        43, 46, 50, 54, 57, 61, 65, 69, 73, 77, 81, 85, 89, 93, 97, 101,
        106, 110, 114, 119, 123, 128, 132, 137, 141, 146, 151, 155, 160, 165, 169, 174,
        179, 184, 189, 194, 199, 204, 209, 214, 219, 224, 229, 234, 239, 245, 250, 255);
    type t_sin is array (0 to 63) of integer range -63 to 63;
    constant C_SIN : t_sin := (
        3, 9, 15, 21, 27, 32, 38, 42, 47, 51, 54, 57, 59, 61, 62, 63,
        63, 62, 61, 59, 57, 54, 51, 47, 42, 38, 32, 27, 21, 15, 9, 3,
        -3, -9, -15, -21, -27, -32, -38, -42, -47, -51, -54, -57, -59, -61, -62, -63,
        -63, -62, -61, -59, -57, -54, -51, -47, -42, -38, -32, -27, -21, -15, -9, -3);
    type t_pal is array (0 to 255) of natural range 0 to 65535;
    constant C_PAL : t_pal := (
        32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896,
        32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896,
        32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896,
        32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896,
        32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896,
        32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896, 32896,
        32901, 32654, 32152, 31394, 30380, 29621, 28607, 27593, 26579, 25309, 24295, 23528, 22243, 20958, 19672, 18643,
        17358, 16330, 15045, 14016, 12988, 11959, 11187, 12462, 13737, 15268, 16544, 18075, 19350, 20881, 22157, 23688,
        34178, 36231, 37773, 38802, 39833, 40351, 40869, 41388, 41906, 42169, 42431, 42694, 42956, 43463, 43706, 44205,
        44446, 44687, 44927, 45166, 45150, 44878, 44607, 44592, 43565, 42292, 40764, 39236, 37708, 35925, 34398, 32615,
        32386, 31621, 30856, 29834, 29068, 28303, 27537, 26515, 25749, 24983, 24217, 23195, 22429, 21663, 20641, 19875,
        19363, 19363, 19362, 19361, 19616, 19615, 19870, 19869, 20124, 20378, 20377, 20887, 21397, 21907, 22162, 22672,
        34686, 36986, 38774, 40050, 41326, 42090, 42854, 43618, 44126, 44890, 45398, 45906, 46414, 46922, 47430, 47682,
        47682, 46660, 45895, 45130, 44365, 43344, 42579, 41558, 40793, 40028, 39007, 38242, 37221, 36456, 35691, 34670,
        34430, 36731, 38519, 39539, 40303, 41067, 41319, 41826, 42078, 42074, 42069, 42065, 42060, 42056, 41542, 36953,
        32873, 29048, 25734, 22419, 19359, 16298, 14258, 15022, 15786, 16550, 17314, 17822, 18586, 19350, 19859, 20623);

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_y4  is array (0 to 8191) of std_logic_vector(3 downto 0);
    type t_y2  is array (0 to 8191) of std_logic_vector(1 downto 0);
    type t_c4  is array (0 to 2047) of std_logic_vector(3 downto 0);
    type t_s16 is array (0 to 255) of std_logic_vector(15 downto 0);
    type t_s32 is array (0 to 255) of std_logic_vector(31 downto 0);

    signal r_ya  : t_y4  := (others => (others => '0'));   -- cell luma, bits 5 .. 2
    signal r_yb  : t_y2  := (others => (others => '0'));   -- cell luma, bits 1 .. 0
    signal r_cu  : t_c4  := (others => (others => '0'));   -- 2 x 2 cells: U bits 5 .. 2
    signal r_cv  : t_c4  := (others => (others => '0'));   --              V bits 5 .. 2
    signal r_cl  : t_c4  := (others => (others => '0'));   --              U bits 1 .. 0 & V bits 1 .. 0
    signal r_cy  : t_s16 := (others => (others => '0'));   -- column sums: luma
    signal r_cc  : t_s32 := (others => (others => '0'));   -- column sums: U (16) & V (16) per two columns
    signal r_lb  : t_s32 := (others => (others => '0'));   -- the line: two banks of 128 columns

    signal s_yaq : std_logic_vector(3 downto 0) := (others => '0');
    signal s_ybq : std_logic_vector(1 downto 0) := (others => '0');
    signal s_cuq, s_cvq, s_clq : std_logic_vector(3 downto 0) := (others => '0');
    signal s_cyq : std_logic_vector(15 downto 0) := (others => '0');
    signal s_ccq : std_logic_vector(31 downto 0) := (others => '0');
    signal s_lq  : std_logic_vector(31 downto 0) := (others => '0');
    signal s_palq : unsigned(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_ya : signal is true;
    attribute no_rw_check of r_yb : signal is true;
    attribute no_rw_check of r_cu : signal is true;
    attribute no_rw_check of r_cv : signal is true;
    attribute no_rw_check of r_cl : signal is true;
    attribute no_rw_check of r_cy : signal is true;
    attribute no_rw_check of r_cc : signal is true;
    attribute no_rw_check of r_lb : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid     : std_logic_vector(3 downto 0) := (others => '0');
    signal s_cls     : unsigned(2 downto 0) := (others => '0');          -- 1080p, 1080i, 720p, 480i, 480p, 576i, 576p
    signal s_vstep_x : unsigned(2 downto 0) := "010";
    signal s_vstep_y : unsigned(11 downto 0) := (others => '0');
    signal s_wm1     : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_fstep   : unsigned(3 downto 0) := (others => '0');
    signal s_strd    : unsigned(6 downto 0) := to_unsigned(120, 7);      -- store columns per row
    signal s_strd2   : unsigned(5 downto 0) := to_unsigned(60, 6);
    signal s_ks      : unsigned(9 downto 0) := to_unsigned(840, 10);     -- 7 rows
    signal s_c3      : unsigned(7 downto 0) := to_unsigned(180, 8);      -- 3 chroma rows
    signal s_gsh     : unsigned(1 downto 0) := "10";                     -- the front's ramp: lines per step
    signal s_e2      : std_logic := '1';                                 -- right edge two pixels wide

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
    signal s2_y, s3_e : unsigned(9 downto 0) := (others => '0');
    signal s2_u, s2_v, s3_u, s3_v, s4_u, s4_v : unsigned(7 downto 0) := (others => '0');
    signal s4_l   : unsigned(8 downto 0) := (others => '0');
    signal s5_y, s5_u, s5_v : unsigned(7 downto 0) := (others => '0');
    type t_sy is array (natural range <>) of std_logic_vector(2 downto 0);
    signal s_sy   : t_sy(1 to 11) := (others => (others => '0'));
    signal s_av   : std_logic_vector(7 downto 1) := (others => '0');     -- s_av(i) is t(4 + i)
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';
    signal s_vx   : unsigned(12 downto 0) := (others => '0');
    signal s_vy   : unsigned(18 downto 0) := (others => '0');
    signal s_o1, s_o2 : unsigned(11 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Gather ("cN" = N clocks after a cell's window ends on the line)
    ---------------------------------------------------------------------------
    signal s_px   : unsigned(5 downto 0) := (others => '0');             -- pixel in the cell
    signal s_c    : unsigned(6 downto 0) := (others => '0');             -- cell column
    signal s_ln   : unsigned(5 downto 0) := (others => '0');             -- line in the cell row
    signal s_row  : unsigned(6 downto 0) := (others => '0');
    signal s_rbg  : unsigned(12 downto 0) := (others => '0');            -- the row's place in the luma store
    signal s_cbg  : unsigned(10 downto 0) := (others => '0');            -- and in the chroma store
    signal s_lastl, s_l0, s_inh : std_logic := '0';
    signal s_nfc  : unsigned(6 downto 0) := (others => '0');             -- whole rows this field
    signal s_ncc  : unsigned(6 downto 0) := (others => '0');             -- whole columns this line
    signal s_yacc : unsigned(13 downto 0) := (others => '0');
    signal s_uacc, s_vacc : unsigned(14 downto 0) := (others => '0');
    signal s_ys, s_us : std_logic_vector(0 to 6) := (others => '0');
    type t_c7 is array (0 to 6) of unsigned(6 downto 0);
    signal s_gc   : t_c7 := (others => (others => '0'));
    signal s_hy, s_hy1, s_hy2, s_hu, s_hu1, s_hu2, s_hv, s_hv1, s_hv2 : unsigned(7 downto 0) := (others => '0');
    signal s_cyq2, s_cyn : unsigned(13 downto 0) := (others => '0');
    signal s_cuq2, s_cun, s_cvq2, s_cvn : unsigned(14 downto 0) := (others => '0');
    signal s_my, s_mu, s_mv : unsigned(7 downto 0) := (others => '0');
    signal s_kyl, s_kyh, s_kul, s_kuh, s_kvl, s_kvh : signed(11 downto 0) := (others => '0');
    signal s_y8, s_u8, s_v8 : unsigned(7 downto 0) := (others => '0');
    signal s_ywe, s_cwe : std_logic := '0';
    signal s_ywa  : unsigned(12 downto 0) := (others => '0');
    signal s_ywd  : unsigned(5 downto 0) := (others => '0');
    signal s_cwa  : unsigned(10 downto 0) := (others => '0');
    signal s_cwu, s_cwv : signed(5 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Pass ("SN" = N clocks after a candidate's address)
    ---------------------------------------------------------------------------
    signal s_trow : unsigned(6 downto 0) := (others => '0');             -- the target line's row
    signal s_tyr  : unsigned(6 downto 0) := (others => '0');             -- and its line in that row
    signal s_a0   : unsigned(12 downto 0) := (others => '0');            -- luma address: 7 rows below, column 0
    signal s_c0   : unsigned(10 downto 0) := (others => '0');
    signal s_t0   : signed(10 downto 0) := (others => '0');              -- 7 cells - line in row
    signal s_rk0  : unsigned(7 downto 0) := (others => '0');             -- row + 7
    signal s_pb, s_db, s_go, s_run : std_logic := '0';
    signal s_pc   : unsigned(6 downto 0) := (others => '0');
    signal s_pk   : unsigned(2 downto 0) := (others => '0');
    signal s_adr, s_ac : unsigned(12 downto 0) := (others => '0');
    signal s_cadr, s_cc : unsigned(10 downto 0) := (others => '0');
    signal s_tk   : signed(10 downto 0) := (others => '0');
    signal s_rk   : unsigned(7 downto 0) := (others => '0');
    signal s_sv, s_sl, s_so : std_logic_vector(1 to 6) := (others => '0');
    type t_tk is array (1 to 4) of signed(10 downto 0);
    signal s_tks  : t_tk := (others => (others => '0'));
    type t_k3 is array (1 to 6) of unsigned(2 downto 0);
    signal s_ks3  : t_k3 := (others => (others => '0'));
    signal s1_ph  : unsigned(7 downto 0) := (others => '0');
    signal s2_y6, s3_y6, s4_y6, s5_y6, s6_y6 : unsigned(5 downto 0) := (others => '0');
    signal s2_u6, s3_u6, s4_u6, s5_u6, s6_u6 : signed(5 downto 0) := (others => '0');
    signal s2_v6, s3_v6, s4_v6, s5_v6, s6_v6 : signed(5 downto 0) := (others => '0');
    signal s2_sin : signed(6 downto 0) := (others => '0');
    signal s3_g   : unsigned(7 downto 0) := (others => '0');
    signal s3_wl  : signed(10 downto 0) := (others => '0');
    signal s3_wh  : signed(9 downto 0) := (others => '0');
    signal s4_hl  : signed(13 downto 0) := (others => '0');
    signal s4_hh  : signed(12 downto 0) := (others => '0');
    signal s4_w   : signed(8 downto 0) := (others => '0');
    signal s5_h   : signed(10 downto 0) := (others => '0');
    signal s5_tk, s5_tke : signed(10 downto 0) := (others => '0');
    signal s5_db  : unsigned(8 downto 0) := (others => '0');
    signal s6_hit, s6_front, s6_el : std_logic := '0';
    signal s6_db  : unsigned(8 downto 0) := (others => '0');
    signal s_won  : std_logic := '0';
    signal w_y6   : unsigned(5 downto 0) := (others => '0');
    signal w_u6, w_v6 : signed(5 downto 0) := (others => '0');
    signal w_front, w_el : std_logic := '0';
    signal w_db   : unsigned(8 downto 0) := (others => '0');
    signal w_k    : unsigned(2 downto 0) := (others => '0');
    signal s_lc   : unsigned(6 downto 0) := (others => '0');

    -- shading ("HN" = N clocks after a column's block is known at H1)
    signal s_em   : std_logic_vector(1 to 4) := (others => '0');
    signal h1_y6  : unsigned(5 downto 0) := (others => '0');
    signal h1_u6, h1_v6 : signed(5 downto 0) := (others => '0');
    signal h1_front, h1_el : std_logic := '0';
    signal h1_db  : unsigned(8 downto 0) := (others => '0');
    signal h1_k   : unsigned(2 downto 0) := (others => '0');
    signal h1_c   : unsigned(6 downto 0) := (others => '0');
    signal h2_f   : unsigned(5 downto 0) := (others => '0');
    signal h2_hu, h2_hm, h3_w, h3_hm : unsigned(7 downto 0) := (others => '0');
    signal h2_wrow, h3_wrow, h4_wrow : std_logic := '0';
    signal h4_ll, h4_lr : std_logic := '0';
    signal h3_py  : signed(12 downto 0) := (others => '0');
    signal h3_cu, h3_cv : signed(9 downto 0) := (others => '0');
    signal h3_f   : unsigned(5 downto 0) := (others => '0');
    signal h4_y   : unsigned(9 downto 0) := (others => '0');
    signal h4_ul, h4_uh, h4_vl, h4_vh : signed(12 downto 0) := (others => '0');
    signal s_lwe  : std_logic := '0';
    signal s_lwa  : unsigned(7 downto 0) := (others => '0');
    signal s_lwd  : std_logic_vector(31 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Screen
    ---------------------------------------------------------------------------
    signal s_lra  : unsigned(7 downto 0) := (others => '0');
    signal s6_re, s7_re, s8_re, s6_wl, s7_wl, s8_wl, s6_wr, s7_wr, s8_wr : std_logic := '0';
    signal s8_y, s8_u, s8_v : unsigned(9 downto 0) := (others => '0');
    signal s8_wrow, s8_ll, s8_lr : std_logic := '0';
    signal s9_y, s9_u, s9_v : unsigned(9 downto 0) := (others => '0');
    signal s10_y, s10_u, s10_v : unsigned(9 downto 0) := (others => '0');
    signal s11_y, s11_u, s11_v : unsigned(9 downto 0) := (others => '0');
    signal s11_py, s11_pu, s11_pv : unsigned(9 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Controls and the field sequencer
    ---------------------------------------------------------------------------
    signal s_cv   : std_logic := '0';
    signal s_nf   : unsigned(3 downto 0) := (others => '0');
    signal s_h1, s_h2, s_h3, s_h4, s_h5, s_h6 : unsigned(9 downto 0) := (others => '0');
    signal s_g12  : unsigned(12 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_st   : unsigned(3 downto 0) := (others => '0');
    signal s_fgo, s_ready : std_logic := '0';
    signal s_z    : unsigned(2 downto 0) := (others => '0');
    signal s_szq  : unsigned(17 downto 0) := (others => '0');
    signal s_cwm1 : unsigned(5 downto 0) := to_unsigned(15, 6);
    signal s_cwm2 : unsigned(5 downto 0) := to_unsigned(14, 6);
    signal s_chm1 : unsigned(5 downto 0) := to_unsigned(15, 6);
    signal s_ch7  : unsigned(6 downto 0) := to_unsigned(16, 7);
    signal s_wsx, s_wsy : unsigned(2 downto 0) := "100";
    signal s_wwm1, s_whm1 : unsigned(5 downto 0) := to_unsigned(15, 6);
    signal s_wa, s_wb, s_wc, s_wd : unsigned(6 downto 0) := (others => '0');
    signal s_hmax : unsigned(8 downto 0) := to_unsigned(112, 9);
    signal s_hs   : unsigned(6 downto 0) := to_unsigned(48, 7);              -- sixteenths of a cell
    signal s_hpl  : signed(11 downto 0) := (others => '0');
    signal s_hph  : signed(10 downto 0) := (others => '0');
    signal s_hp   : unsigned(8 downto 0) := to_unsigned(48, 9);
    signal s_wa5  : unsigned(4 downto 0) := (others => '0');
    signal s_awq  : signed(12 downto 0) := (others => '0');
    signal s_awp  : unsigned(6 downto 0) := (others => '0');
    signal s_wt   : unsigned(7 downto 0) := (others => '0');
    signal s_floor : unsigned(7 downto 0) := (others => '0');
    signal s_fb   : unsigned(4 downto 0) := to_unsigned(10, 5);
    signal s_pm   : unsigned(2 downto 0) := (others => '0');
    signal s_gain : unsigned(5 downto 0) := to_unsigned(32, 6);
    signal s_nfm1, s_ngm1, s_ncm1 : unsigned(6 downto 0) := (others => '0');
    signal s_fcq  : unsigned(11 downto 0) := (others => '0');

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
                    s_vstep_x <= "100"; s_wm1 <= to_unsigned(719, 11);
                    s_strd <= to_unsigned(96, 7); s_strd2 <= to_unsigned(48, 6);
                    s_ks <= to_unsigned(672, 10); s_c3 <= to_unsigned(144, 8);
                when 5 | 6 | 14 =>
                    s_vstep_x <= "011"; s_wm1 <= to_unsigned(1279, 11);
                    s_strd <= to_unsigned(120, 7); s_strd2 <= to_unsigned(60, 6);
                    s_ks <= to_unsigned(840, 10); s_c3 <= to_unsigned(180, 8);
                when others =>
                    s_vstep_x <= "010"; s_wm1 <= to_unsigned(1919, 11);
                    s_strd <= to_unsigned(120, 7); s_strd2 <= to_unsigned(60, 6);
                    s_ks <= to_unsigned(840, 10); s_c3 <= to_unsigned(180, 8);
            end case;
            s_e2 <= '0';
            case to_integer(unsigned(s_tid)) is
                when 0          => s_cls <= "011"; s_gsh <= "00";     -- 480i
                when 4          => s_cls <= "100"; s_gsh <= "01";     -- 480p
                when 8          => s_cls <= "101"; s_gsh <= "00";     -- 576i
                when 12         => s_cls <= "110"; s_gsh <= "01";     -- 576p
                when 5 | 6 | 14 => s_cls <= "010"; s_gsh <= "01";     -- 720p
                when 1 | 2 | 10 => s_cls <= "001"; s_gsh <= "01"; s_e2 <= '1';     -- 1080i
                when others     => s_cls <= "000"; s_gsh <= "10"; s_e2 <= '1';     -- 1080p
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
    -- Input side: latch, field detect, 8-bit luma and chroma (or the Osc source)
    ---------------------------------------------------------------------------
    p_in : process(clk)
        variable v_go : std_logic;
        variable v_xp, v_yi, v_u1, v_u2 : unsigned(11 downto 0);
        variable v_t1, v_t4, v_t5 : unsigned(7 downto 0);
        variable v_t2 : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            -- t1: input latch (U/V swapped here and again at the output)
            s1_y  <= unsigned(data_in.y);
            s1_u  <= unsigned(data_in.v);
            s1_v  <= unsigned(data_in.u);
            s_sy(1) <= data_in.field_n & data_in.vsync_n & data_in.hsync_n;
            for i in 2 to 11 loop
                s_sy(i) <= s_sy(i - 1);
            end loop;
            s_av <= s_av(6 downto 1) & g_avid;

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

            -- virtual coordinates (1080-line units) for the Osc source, one clock ahead of g_avid
            v_go := '0';
            if (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') then
                v_go := '1';
            end if;
            if v_go = '1' then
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

            -- t2 .. t4: luma above black as 0 .. 255 (x 0.289); chroma to 8 bits
            s2_y <= s1_y; s2_u <= s1_u(9 downto 2); s2_v <= s1_v(9 downto 2);
            if s2_y > 64 then s3_e <= s2_y - 64; else s3_e <= (others => '0'); end if;
            s3_u <= s2_u; s3_v <= s2_v;
            s4_l <= resize(s3_e(9 downto 2), 9) + resize(s3_e(9 downto 5), 9) + resize(s3_e(9 downto 7), 9);
            s4_u <= s3_u; s4_v <= s3_v;

            -- t5: the source. Osc = two sets of slow diagonal bands
            v_xp := s_vx(12 downto 1);
            v_u1 := v_xp + s_o1;
            v_u2 := v_xp - s_o2;
            if v_u1(8) = '1' then v_t1 := not v_u1(7 downto 0); else v_t1 := v_u1(7 downto 0); end if;
            if v_u2(7) = '1' then v_t2 := not v_u2(6 downto 0); else v_t2 := v_u2(6 downto 0); end if;
            if v_u2(9) = '1' then v_t4 := not v_u2(8 downto 1); else v_t4 := v_u2(8 downto 1); end if;
            if v_u1(10) = '1' then v_t5 := not v_u1(9 downto 2); else v_t5 := v_u1(9 downto 2); end if;
            if s_sw(4) = '1' then
                s5_y <= resize(v_t1(7 downto 1), 8) + resize(v_t2, 8);
                s5_u <= to_unsigned(64, 8) + resize(v_t4(7 downto 1), 8);
                s5_v <= to_unsigned(64, 8) + resize(v_t5(7 downto 1), 8);
            else
                if s4_l(8) = '1' then
                    s5_y <= to_unsigned(255, 8);
                else
                    s5_y <= s4_l(7 downto 0);
                end if;
                s5_u <= s4_u;
                s5_v <= s4_v;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    p_rya : process(clk)
    begin
        if rising_edge(clk) then
            if s_ywe = '1' then
                r_ya(to_integer(s_ywa)) <= std_logic_vector(s_ywd(5 downto 2));
            end if;
            s_yaq <= r_ya(to_integer(s_adr));
        end if;
    end process;

    p_ryb : process(clk)
    begin
        if rising_edge(clk) then
            if s_ywe = '1' then
                r_yb(to_integer(s_ywa)) <= std_logic_vector(s_ywd(1 downto 0));
            end if;
            s_ybq <= r_yb(to_integer(s_adr));
        end if;
    end process;

    p_rcu : process(clk)
    begin
        if rising_edge(clk) then
            if s_cwe = '1' then
                r_cu(to_integer(s_cwa)) <= std_logic_vector(s_cwu(5 downto 2));
            end if;
            s_cuq <= r_cu(to_integer(s_cadr));
        end if;
    end process;

    p_rcv : process(clk)
    begin
        if rising_edge(clk) then
            if s_cwe = '1' then
                r_cv(to_integer(s_cwa)) <= std_logic_vector(s_cwv(5 downto 2));
            end if;
            s_cvq <= r_cv(to_integer(s_cadr));
        end if;
    end process;

    p_rcl : process(clk)
    begin
        if rising_edge(clk) then
            if s_cwe = '1' then
                r_cl(to_integer(s_cwa)) <= std_logic_vector(s_cwu(1 downto 0)) & std_logic_vector(s_cwv(1 downto 0));
            end if;
            s_clq <= r_cl(to_integer(s_cadr));
        end if;
    end process;

    p_rcy : process(clk)
    begin
        if rising_edge(clk) then
            if s_ys(3) = '1' then
                r_cy(to_integer('0' & s_gc(3))) <= "00" & std_logic_vector(s_cyn);
            end if;
            s_cyq <= r_cy(to_integer('0' & s_gc(0)));
        end if;
    end process;

    p_rcc : process(clk)
    begin
        if rising_edge(clk) then
            if s_us(3) = '1' and s_row(0) = '0' then
                r_cc(to_integer("00" & s_gc(3)(6 downto 1))) <= '0' & std_logic_vector(s_cun) & '0' & std_logic_vector(s_cvn);
            end if;
            s_ccq <= r_cc(to_integer("00" & s_gc(0)(6 downto 1)));
        end if;
    end process;

    p_rlb : process(clk)
    begin
        if rising_edge(clk) then
            if s_lwe = '1' then
                r_lb(to_integer(s_lwa)) <= s_lwd;
            end if;
            s_lq <= r_lb(to_integer(s_lra));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Gather: cell means of this field into the store
    ---------------------------------------------------------------------------
    p_gat : process(clk)
        variable v_ls  : std_logic;
        variable v_inw : boolean;
        variable v_ya  : unsigned(13 downto 0);
        variable v_ua, v_va : unsigned(14 downto 0);
        variable v_s14 : unsigned(13 downto 0);
        variable v_s15 : unsigned(14 downto 0);
        variable v_e   : signed(8 downto 0);
        variable v_q   : signed(15 downto 0);
        variable v_r   : signed(11 downto 0);
        variable v_9   : unsigned(8 downto 0);
        variable v_c   : signed(9 downto 0);
    begin
        if rising_edge(clk) then
            v_ls := g_avid and not s_av(1);

            -- lines and rows
            if s_ln = s_chm1 then s_lastl <= '1'; else s_lastl <= '0'; end if;
            if s_ln = 0 then s_l0 <= '1'; else s_l0 <= '0'; end if;
            if s_ln <= s_whm1 then s_inh <= '1'; else s_inh <= '0'; end if;
            if v_ls = '1' then
                s_px <= (others => '0');
                s_c  <= (others => '0');
                if s_nav(10) = '1' then
                    s_ln  <= (others => '0');
                    s_row <= (others => '0');
                    s_rbg <= (others => '0');
                    s_cbg <= (others => '0');
                    s_nfc <= (others => '0');
                elsif s_ln = s_chm1 then
                    s_ln  <= (others => '0');
                    s_row <= s_row + 1;
                    s_rbg <= s_rbg + resize(s_strd, 13);
                    if s_row(0) = '1' then
                        s_cbg <= s_cbg + resize(s_strd2, 11);
                    end if;
                else
                    s_ln <= s_ln + 1;
                end if;
            end if;
            if s_av(1) = '0' and s_av(2) = '1' then
                s_ncc <= s_c;
                if s_ln = s_chm1 then
                    s_nfc <= s_row + 1;
                end if;
            end if;

            -- c0: sums along the line over the cell's window (chroma over the windows of a pair of cells)
            s_ys <= '0' & s_ys(0 to 5);
            s_us <= '0' & s_us(0 to 5);
            if s_av(1) = '1' then
                v_inw := s_px <= s_wwm1;
                if s_px = 0 then
                    v_ya := resize(s5_y, 14);
                else
                    v_ya := s_yacc + resize(s5_y, 14);
                end if;
                if s_px = 0 and s_c(0) = '0' then
                    v_ua := resize(s5_u, 15);
                    v_va := resize(s5_v, 15);
                else
                    v_ua := s_uacc + resize(s5_u, 15);
                    v_va := s_vacc + resize(s5_v, 15);
                end if;
                if v_inw then
                    s_yacc <= v_ya;
                    s_uacc <= v_ua;
                    s_vacc <= v_va;
                end if;
                if s_px = s_wwm1 then
                    s_ys(0) <= '1';
                    s_gc(0) <= s_c;
                    case to_integer(s_wsx) is
                        when 3      => s_hy <= v_ya(10 downto 3);
                        when 4      => s_hy <= v_ya(11 downto 4);
                        when 5      => s_hy <= v_ya(12 downto 5);
                        when others => s_hy <= v_ya(13 downto 6);
                    end case;
                    if s_c(0) = '1' then
                        s_us(0) <= '1';
                        case to_integer(s_wsx) is
                            when 3      => s_hu <= v_ua(11 downto 4);  s_hv <= v_va(11 downto 4);
                            when 4      => s_hu <= v_ua(12 downto 5);  s_hv <= v_va(12 downto 5);
                            when 5      => s_hu <= v_ua(13 downto 6);  s_hv <= v_va(13 downto 6);
                            when others => s_hu <= v_ua(14 downto 7);  s_hv <= v_va(14 downto 7);
                        end case;
                    end if;
                end if;
                if s_px = s_cwm1 then
                    s_px <= (others => '0');
                    s_c  <= s_c + 1;
                else
                    s_px <= s_px + 1;
                end if;
            end if;

            -- c1 .. c3: column sums over the window's lines (memory out c1, re-registered c2, added c3,
            -- written back c4). Chroma sums are made on even rows and kept through the odd row
            for i in 1 to 6 loop
                s_gc(i) <= s_gc(i - 1);
            end loop;
            s_hy1 <= s_hy; s_hy2 <= s_hy1;
            s_hu1 <= s_hu; s_hu2 <= s_hu1;
            s_hv1 <= s_hv; s_hv2 <= s_hv1;
            s_cyq2 <= unsigned(s_cyq(13 downto 0));
            s_cuq2 <= unsigned(s_ccq(30 downto 16));
            s_cvq2 <= unsigned(s_ccq(14 downto 0));
            if s_l0 = '1' then v_s14 := (others => '0'); else v_s14 := s_cyq2; end if;
            if s_inh = '1' then v_s14 := v_s14 + resize(s_hy2, 14); end if;
            s_cyn <= v_s14;
            if s_row(0) = '1' then
                s_cun <= s_cuq2;
                s_cvn <= s_cvq2;
            else
                if s_l0 = '1' then v_s15 := (others => '0'); else v_s15 := s_cuq2; end if;
                if s_inh = '1' then v_s15 := v_s15 + resize(s_hu2, 15); end if;
                s_cun <= v_s15;
                if s_l0 = '1' then v_s15 := (others => '0'); else v_s15 := s_cvq2; end if;
                if s_inh = '1' then v_s15 := v_s15 + resize(s_hv2, 15); end if;
                s_cvn <= v_s15;
            end if;

            -- c4: the cell's mean
            case to_integer(s_wsy) is
                when 2      => s_my <= s_cyn(9 downto 2);   s_mu <= s_cun(9 downto 2);   s_mv <= s_cvn(9 downto 2);
                when 3      => s_my <= s_cyn(10 downto 3);  s_mu <= s_cun(10 downto 3);  s_mv <= s_cvn(10 downto 3);
                when 4      => s_my <= s_cyn(11 downto 4);  s_mu <= s_cun(11 downto 4);  s_mv <= s_cvn(11 downto 4);
                when 5      => s_my <= s_cyn(12 downto 5);  s_mu <= s_cun(12 downto 5);  s_mv <= s_cvn(12 downto 5);
                when others => s_my <= s_cyn(13 downto 6);  s_mu <= s_cun(13 downto 6);  s_mv <= s_cvn(13 downto 6);
            end case;

            -- c5, c6: camera strength, (x - 128) * gain / 32 + 128
            v_e := signed('0' & s_my) - 128;
            s_kyl <= f_mul(v_e, s_gain(2 downto 0));
            s_kyh <= f_mul(v_e, s_gain(5 downto 3));
            v_e := signed('0' & s_mu) - 128;
            s_kul <= f_mul(v_e, s_gain(2 downto 0));
            s_kuh <= f_mul(v_e, s_gain(5 downto 3));
            v_e := signed('0' & s_mv) - 128;
            s_kvl <= f_mul(v_e, s_gain(2 downto 0));
            s_kvh <= f_mul(v_e, s_gain(5 downto 3));
            v_q := resize(s_kyl, 16) + shift_left(resize(s_kyh, 16), 3);
            v_r := resize(shift_right(v_q, 5), 12) + 128;
            if v_r < 0 then s_y8 <= (others => '0'); elsif v_r > 255 then s_y8 <= (others => '1'); else s_y8 <= unsigned(v_r(7 downto 0)); end if;
            v_q := resize(s_kul, 16) + shift_left(resize(s_kuh, 16), 3);
            v_r := resize(shift_right(v_q, 5), 12) + 128;
            if v_r < 0 then s_u8 <= (others => '0'); elsif v_r > 255 then s_u8 <= (others => '1'); else s_u8 <= unsigned(v_r(7 downto 0)); end if;
            v_q := resize(s_kvl, 16) + shift_left(resize(s_kvh, 16), 3);
            v_r := resize(shift_right(v_q, 5), 12) + 128;
            if v_r < 0 then s_v8 <= (others => '0'); elsif v_r > 255 then s_v8 <= (others => '1'); else s_v8 <= unsigned(v_r(7 downto 0)); end if;

            -- c7: into the store on the row's last line (chroma on the last line of odd rows)
            s_ywe <= s_ys(6) and s_lastl and not s_sw(1);
            s_ywa <= s_rbg + resize(s_gc(6), 13);
            v_9   := resize(s_y8, 9) + 2;
            if v_9(8) = '1' then
                s_ywd <= (others => '1');
            else
                s_ywd <= v_9(7 downto 2);
            end if;
            s_cwe <= s_us(6) and s_lastl and s_row(0) and not s_sw(1);
            s_cwa <= s_cbg + resize(s_gc(6)(6 downto 1), 11);
            v_c   := signed(resize(s_u8, 10)) - 126;
            if v_c > 127 then s_cwu <= to_signed(31, 6); else s_cwu <= v_c(7 downto 2); end if;
            v_c   := signed(resize(s_v8, 10)) - 126;
            if v_c > 127 then s_cwv <= to_signed(31, 6); else s_cwv <= v_c(7 downto 2); end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Pass: the next line's blocks, column by column, into the line memory
    ---------------------------------------------------------------------------
    p_pass : process(clk)
        variable v_ls  : std_logic;
        variable v_dec : boolean;
        variable v_ok  : std_logic;
        variable v_i6  : unsigned(5 downto 0);
        variable v_g   : signed(9 downto 0);
        variable v_w   : signed(13 downto 0);
        variable v_hq  : signed(18 downto 0);
        variable v_h   : signed(11 downto 0);
        variable v_d, v_e : signed(11 downto 0);
        variable v_db  : signed(11 downto 0);
        variable v_st  : unsigned(8 downto 0);
        variable v_rp  : unsigned(5 downto 0);
        variable v_dbs : unsigned(8 downto 0);
        variable v_fl  : unsigned(4 downto 0);
        variable v_rr  : unsigned(7 downto 0);
        variable v_hu, v_hw : unsigned(7 downto 0);
        variable v_cu, v_cv : signed(11 downto 0);
        variable v_y7  : signed(16 downto 0);
        variable v_yo  : signed(13 downto 0);
        variable v_cq  : signed(15 downto 0);
        variable v_co  : signed(11 downto 0);
        variable v_u9, v_v9 : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            v_ls := g_avid and not s_av(1);

            -- the target line: the first line from the sequencer (in vertical blanking), then one on at every
            -- line start. Past the last whole row the row stays and the line in the row keeps counting
            s_go <= '0';
            if s_fgo = '1' then
                s_trow <= (others => '0');
                s_tyr  <= (others => '0');
                s_a0   <= resize(s_ks, 13);
                s_c0   <= resize(s_c3, 11);
                s_t0   <= signed(resize(s_hmax, 11));
                s_rk0  <= to_unsigned(7, 8);
                s_pb   <= '0';
                s_go   <= '1';
            elsif v_ls = '1' then
                s_db <= s_pb;
                s_pb <= not s_pb;
                s_go <= '1';
                if s_tyr = resize(s_chm1, 7) and s_trow /= s_nfm1 then
                    s_tyr  <= (others => '0');
                    s_trow <= s_trow + 1;
                    s_a0   <= s_a0 + resize(s_strd, 13);
                    s_rk0  <= s_rk0 + 1;
                    s_t0   <= signed(resize(s_hmax, 11));
                    if s_rk0(0) = '1' and s_rk0(7 downto 1) < resize(s_ngm1, 7) then
                        s_c0 <= s_c0 + resize(s_strd2, 11);
                    end if;
                elsif s_tyr /= 127 then
                    s_tyr <= s_tyr + 1;
                    s_t0  <= s_t0 - 1;
                end if;
            end if;

            -- S0: the candidates' addresses, nearest (7 rows below) first
            v_dec := s_rk(0) = '0' and s_rk(7 downto 1) <= resize(s_ngm1, 7);
            if s_go = '1' then
                s_run  <= '1';
                s_pc   <= (others => '0');
                s_pk   <= "111";
                s_adr  <= s_a0;
                s_ac   <= s_a0;
                s_cadr <= s_c0;
                s_cc   <= s_c0;
                s_tk   <= s_t0;
                s_rk   <= s_rk0;
            elsif s_run = '1' then
                if s_pk = 0 then
                    if s_pc = s_ncm1 then
                        s_run <= '0';
                    end if;
                    s_pc  <= s_pc + 1;
                    s_pk  <= "111";
                    s_adr <= s_ac + 1;
                    s_ac  <= s_ac + 1;
                    if s_pc(0) = '1' then
                        s_cadr <= s_cc + 1;
                        s_cc   <= s_cc + 1;
                    else
                        s_cadr <= s_cc;
                    end if;
                    s_tk <= s_t0;
                    s_rk <= s_rk0;
                else
                    s_pk  <= s_pk - 1;
                    s_adr <= s_adr - resize(s_strd, 13);
                    if v_dec then
                        s_cadr <= s_cadr - resize(s_strd2, 11);
                    end if;
                    s_tk <= s_tk - signed(resize(s_ch7, 11));
                    s_rk <= s_rk - 1;
                end if;
            end if;

            -- S1: (memories out); the wave's phase at this cell
            v_ok := '0';
            if s_pk = 0 or s_rk <= resize(s_nfm1, 8) then v_ok := '1'; end if;
            s_sv <= s_run & s_sv(1 to 5);
            if s_pk = 0 then s_sl <= s_run & s_sl(1 to 5); else s_sl <= '0' & s_sl(1 to 5); end if;
            s_so <= v_ok & s_so(1 to 5);
            s_tks(1) <= s_tk;
            for i in 2 to 4 loop s_tks(i) <= s_tks(i - 1); end loop;
            s_ks3(1) <= s_pk;
            for i in 2 to 6 loop s_ks3(i) <= s_ks3(i - 1); end loop;
            s1_ph <= resize(s_pc & "000", 8) + (s_rk(4 downto 0) & "000") + (s_rk(5 downto 0) & "00") + s_wt;

            -- S2: the cell; the sine
            s2_y6  <= unsigned(s_yaq) & unsigned(s_ybq);
            s2_u6  <= signed(s_cuq) & signed(s_clq(3 downto 2));
            s2_v6  <= signed(s_cvq) & signed(s_clq(1 downto 0));
            s2_sin <= to_signed(C_SIN(to_integer(s1_ph(7 downto 2))), 7);

            -- S3: the height curve less the floor (Raise Dark: from the inverse luma); wave x amount
            if s_sw(0) = '1' then v_i6 := not s2_y6; else v_i6 := s2_y6; end if;
            v_g := to_signed(C_GAM(to_integer(v_i6)), 10) - signed(resize(s_floor, 10));
            if v_g < 0 then
                s3_g <= (others => '0');
            else
                s3_g <= unsigned(v_g(7 downto 0));
            end if;
            s3_wl <= f_mul(s2_sin, s_awp(3 downto 0));
            s3_wh <= f_mul(s2_sin, s_awp(6 downto 4));
            s3_y6 <= s2_y6; s3_u6 <= s2_u6; s3_v6 <= s2_v6;

            -- S4: x height
            s4_hl <= f_mul(signed('0' & s3_g), s_hp(4 downto 0));
            s4_hh <= f_mul(signed('0' & s3_g), s_hp(8 downto 5));
            v_w   := resize(s3_wl, 14) + shift_left(resize(s3_wh, 14), 4);
            s4_w  <= resize(shift_right(v_w, 6), 9);
            s4_y6 <= s3_y6; s4_u6 <= s3_u6; s4_v6 <= s3_v6;

            -- S5: the height in lines (never above 7 cells: Height tops out at 5.4 cells and Wave at 1.5, so
            -- only the sign needs a test); where this candidate's top and base lie
            v_hq := resize(s4_hl, 19) + shift_left(resize(s4_hh, 19), 5);
            v_h  := resize(shift_right(v_hq, 8), 12) + resize(s4_w, 12);
            if v_h(11) = '1' then
                s5_h <= (others => '0');
            else
                s5_h <= v_h(10 downto 0);
            end if;
            s5_tk  <= s_tks(4);
            s5_tke <= s_tks(4) + signed(resize(s_ch7, 11));
            v_db   := resize(s_tks(4), 12) + signed(resize(s_chm1, 12));
            if v_db < 0 then
                s5_db <= (others => '0');
            else
                s5_db <= unsigned(v_db(8 downto 0));
            end if;
            s5_y6 <= s4_y6; s5_u6 <= s4_u6; s5_v6 <= s4_v6;

            -- S6: does it cover the line; top or front
            v_d := resize(s5_h, 12) - resize(s5_tk, 12);
            v_e := resize(s5_h, 12) - resize(s5_tke, 12);
            if v_d(11) = '0' and s_so(5) = '1' then s6_hit <= '1'; else s6_hit <= '0'; end if;
            s6_front <= not v_e(11);
            if v_e = -1 then s6_el <= '1'; else s6_el <= '0'; end if;
            s6_db <= s5_db;
            s6_y6 <= s5_y6; s6_u6 <= s5_u6; s6_v6 <= s5_v6;

            -- S7 / H1: the first that covers is the block seen; the column's last candidate (the pixel's own
            -- row) always covers
            s_em <= '0' & s_em(1 to 3);
            if s_go = '1' then
                s_lc  <= (others => '0');
                s_won <= '0';
            elsif s_sv(6) = '1' then
                if s6_hit = '1' and s_won = '0' then
                    s_won   <= '1';
                    w_y6    <= s6_y6;  w_u6 <= s6_u6;  w_v6 <= s6_v6;
                    w_front <= s6_front;
                    w_el    <= s6_el;
                    w_db    <= s6_db;
                    w_k     <= s_ks3(6);
                end if;
                if s_sl(6) = '1' then
                    s_won   <= '0';
                    s_em(1) <= '1';
                    h1_c    <= s_lc;
                    s_lc    <= s_lc + 1;
                    if s_won = '1' then
                        h1_y6 <= w_y6;  h1_u6 <= w_u6;  h1_v6 <= w_v6;
                        h1_front <= w_front;  h1_el <= w_el;  h1_db <= w_db;  h1_k <= w_k;
                    else
                        h1_y6 <= s6_y6;  h1_u6 <= s6_u6;  h1_v6 <= s6_v6;
                        h1_front <= s6_front;  h1_el <= s6_el;  h1_db <= s6_db;  h1_k <= s_ks3(6);
                    end if;
                end if;
            end if;

            -- H2: the factor (/ 32): top 36, the top's lower edge 29, front = Shade + a ramp up from the base;
            -- the paint; the front's windows: floors half a window tall, lit by a hash of block and floor
            case s_gsh is
                when "00"   => v_st := h1_db;
                when "01"   => v_st := shift_right(h1_db, 1);
                when others => v_st := shift_right(h1_db, 2);
            end case;
            if v_st > 7 then v_rp := to_unsigned(7, 6); else v_rp := resize(v_st(2 downto 0), 6); end if;
            if h1_front = '1' then
                h2_f <= resize(s_fb, 6) + v_rp;
            elsif h1_el = '1' and s_sw(2) = '0' then
                h2_f <= to_unsigned(29, 6);
            else
                h2_f <= to_unsigned(36, 6);
            end if;
            s_palq <= to_unsigned(C_PAL(to_integer(s_pm & h1_y6(5 downto 1))), 16);
            case to_integer(s_wsy) is
                when 2      => v_dbs := h1_db(7 downto 0) & '0';
                when 3      => v_dbs := h1_db;
                when 4      => v_dbs := shift_right(h1_db, 1);
                when 5      => v_dbs := shift_right(h1_db, 2);
                when others => v_dbs := shift_right(h1_db, 3);
            end case;
            h2_wrow <= h1_front and s_sw(3) and (v_dbs(1) xor v_dbs(0));
            v_fl := v_dbs(6 downto 2);
            v_rr := resize(s_trow, 8) + resize(h1_k, 8);
            h2_hu <= resize(h1_c, 8) + shift_left(resize(h1_c, 8), 2) + v_rr + shift_left(v_rr, 1)
                     + shift_left(resize(v_fl, 8), 3) - resize(v_fl, 8);
            h2_hm <= resize(h1_c, 8) xor rotate_left(v_rr, 2) xor rotate_left(resize(v_fl, 8), 5);

            -- H3: luma x factor; the chroma to use
            h3_py <= f_mul(signed('0' & h1_y6), h2_f);
            h3_f  <= h2_f;
            case to_integer(s_pm) is
                when 0 =>
                    v_cu := shift_left(resize(h1_u6, 12), 4);
                    v_cv := shift_left(resize(h1_v6, 12), 4);
                when 1 =>
                    v_cu := shift_left(resize(h1_u6, 12), 5);
                    v_cv := shift_left(resize(h1_v6, 12), 5);
                when 2 =>
                    v_cu := (others => '0');
                    v_cv := (others => '0');
                when others =>
                    v_cu := shift_left(signed(resize(s_palq(15 downto 8), 12)) - 128, 2);
                    v_cv := shift_left(signed(resize(s_palq(7 downto 0), 12)) - 128, 2);
            end case;
            if v_cu > 511 then h3_cu <= to_signed(511, 10); elsif v_cu < -511 then h3_cu <= to_signed(-511, 10); else h3_cu <= v_cu(9 downto 0); end if;
            if v_cv > 511 then h3_cv <= to_signed(511, 10); elsif v_cv < -511 then h3_cv <= to_signed(-511, 10); else h3_cv <= v_cv(9 downto 0); end if;
            h3_w  <= (h2_hu xor rotate_left(h2_hu, 3)) + rotate_left(h2_hu, 5) + 53;
            h3_hm <= h2_hm;
            h3_wrow <= h2_wrow;

            -- H4: Y = 64 + luma x factor x 7 / 16, held to 760; chroma x factor
            v_y7 := shift_left(resize(h3_py, 17), 3) - resize(h3_py, 17);
            v_yo := resize(shift_right(v_y7, 4), 14) + 64;
            if v_yo > 760 then
                h4_y <= to_unsigned(760, 10);
            else
                h4_y <= unsigned(v_yo(9 downto 0));
            end if;
            h4_ul <= f_mul(h3_cu, h3_f(2 downto 0));
            h4_uh <= f_mul(h3_cu, h3_f(5 downto 3));
            h4_vl <= f_mul(h3_cv, h3_f(2 downto 0));
            h4_vh <= f_mul(h3_cv, h3_f(5 downto 3));
            h4_wrow <= h3_wrow;
            v_hu := h3_w xor shift_right(h3_w, 4);
            v_hw := shift_left(v_hu, 3) + shift_left(v_hu, 2) + v_hu + h3_hm;
            v_hw := v_hw xor shift_right(v_hw, 3);
            if v_hw(2 downto 0) < 3 then h4_ll <= '1'; else h4_ll <= '0'; end if;
            if v_hw(5 downto 3) < 3 then h4_lr <= '1'; else h4_lr <= '0'; end if;

            -- H5: into the line memory: Y (10) & U (9) & V (9) & window row & lit left & lit right & 0
            v_cq := resize(h4_ul, 16) + shift_left(resize(h4_uh, 16), 3);
            v_co := resize(shift_right(v_cq, 5), 12) + 512;
            if v_co < 16 then v_u9 := to_unsigned(16, 10); elsif v_co > 1007 then v_u9 := to_unsigned(1007, 10); else v_u9 := unsigned(v_co(9 downto 0)); end if;
            v_cq := resize(h4_vl, 16) + shift_left(resize(h4_vh, 16), 3);
            v_co := resize(shift_right(v_cq, 5), 12) + 512;
            if v_co < 16 then v_v9 := to_unsigned(16, 10); elsif v_co > 1007 then v_v9 := to_unsigned(1007, 10); else v_v9 := unsigned(v_co(9 downto 0)); end if;
            s_lwe <= s_em(4);
            s_lwa <= s_pb & h1_c;
            s_lwd <= std_logic_vector(h4_y) & std_logic_vector(v_u9(9 downto 1)) & std_logic_vector(v_v9(9 downto 1))
                     & h4_wrow & h4_ll & h4_lr & '0';
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Screen
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_px7 : unsigned(6 downto 0);
        variable v_win, v_lit : std_logic;
        variable v_d  : unsigned(9 downto 0);
        variable v_nx, v_pv : unsigned(9 downto 0);
        variable v_s  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- t6: the column this pixel is in (a part cell at the line's end shows the last whole one); the
            -- block's right edge; the two windows' columns
            if s_c = s_ncc then
                s_lra <= s_db & s_ncm1;
            else
                s_lra <= s_db & s_c;
            end if;
            v_px7 := resize(s_px, 7);
            s6_re <= '0';
            if s_sw(2) = '0' and (s_px = s_cwm1 or (s_e2 = '1' and s_px = s_cwm2)) then
                s6_re <= '1';
            end if;
            if v_px7 >= s_wa and v_px7 < s_wb then s6_wl <= '1'; else s6_wl <= '0'; end if;
            if v_px7 >= s_wc and v_px7 < s_wd then s6_wr <= '1'; else s6_wr <= '0'; end if;
            s7_re <= s6_re; s7_wl <= s6_wl; s7_wr <= s6_wr;

            -- t8: the line memory's word
            s8_y    <= unsigned(s_lq(31 downto 22));
            s8_u    <= unsigned(s_lq(21 downto 13)) & '0';
            s8_v    <= unsigned(s_lq(12 downto 4)) & '0';
            s8_wrow <= s_lq(3);
            s8_ll   <= s_lq(2);
            s8_lr   <= s_lq(1);
            s8_re <= s7_re; s8_wl <= s7_wl; s8_wr <= s7_wr;

            -- t9: lit windows, dark windows, the right edge
            v_win := s8_wrow and (s8_wl or s8_wr);
            v_lit := (s8_wl and s8_ll) or (s8_wr and s8_lr);
            v_d   := s8_y - 64;
            s9_u  <= s8_u;
            s9_v  <= s8_v;
            if s_ready = '0' then
                s9_y <= to_unsigned(64, 10);
                s9_u <= to_unsigned(512, 10);
                s9_v <= to_unsigned(512, 10);
            elsif v_win = '1' and v_lit = '1' then
                s9_y <= to_unsigned(700, 10);
                s9_u <= to_unsigned(432, 10);
                s9_v <= to_unsigned(552, 10);
            elsif v_win = '1' then
                s9_y <= s8_y - shift_right(v_d, 1);
            elsif s8_re = '1' then
                s9_y <= s8_y - shift_right(v_d, 2);
            else
                s9_y <= s8_y;
            end if;

            -- t11: [1 2 1] / 4 on Y, U and V, the line's end pixels repeated
            s10_y <= s9_y; s10_u <= s9_u; s10_v <= s9_v;
            s11_py <= s10_y; s11_pu <= s10_u; s11_pv <= s10_v;
            if s_av(5) = '1' then v_nx := s9_y; else v_nx := s10_y; end if;
            if s_av(7) = '1' then v_pv := s11_py; else v_pv := s10_y; end if;
            v_s := resize(v_nx, 12) + resize(s10_y & '0', 12) + resize(v_pv, 12) + 2;
            s11_y <= v_s(11 downto 2);
            if s_av(5) = '1' then v_nx := s9_u; else v_nx := s10_u; end if;
            if s_av(7) = '1' then v_pv := s11_pu; else v_pv := s10_u; end if;
            v_s := resize(v_nx, 12) + resize(s10_u & '0', 12) + resize(v_pv, 12) + 2;
            s11_u <= v_s(11 downto 2);
            if s_av(5) = '1' then v_nx := s9_v; else v_nx := s10_v; end if;
            if s_av(7) = '1' then v_pv := s11_pv; else v_pv := s10_v; end if;
            v_s := resize(v_nx, 12) + resize(s10_v & '0', 12) + resize(v_pv, 12) + 2;
            s11_v <= v_s(11 downto 2);

            -- t12: gate (U and V exchanged for the hardware)
            if s_av(7) = '1' then
                s_out.y <= std_logic_vector(s11_y);
                s_out.u <= std_logic_vector(s11_v);
                s_out.v <= std_logic_vector(s11_u);
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= s_av(7);
            s_out.field_n <= s_sy(11)(2);
            s_out.vsync_n <= s_sy(11)(1);
            s_out.hsync_n <= s_sy(11)(0);
        end if;
    end process;

    data_out <= s_out;

    ---------------------------------------------------------------------------
    -- Sequencer: once a field, in vertical blanking; it ends by starting the
    -- pass for the field's first line
    ---------------------------------------------------------------------------
    p_seq : process(clk)
        variable v_k  : unsigned(9 downto 0);
        variable v_w  : unsigned(16 downto 0);
        variable v_cw : unsigned(6 downto 0);
        variable v_p  : signed(15 downto 0);
    begin
        if rising_edge(clk) then
            s_szq <= to_unsigned(C_SZ(to_integer(s_cls & s_z)), 18);
            s_fgo <= '0';

            if s_fld = '1' then
                -- knobs hold inside +-3 counts (they follow freely for the first 15 fields); Height glides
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
                s_wt  <= s_wt + resize(s_fstep(3 downto 1), 8);
                s_z   <= s_h1(9 downto 7);
                -- what the last field measured: whole rows, whole pairs of rows, whole columns
                if s_nfc >= 8 then
                    s_nfm1 <= s_nfc - 1;
                    s_ngm1 <= resize(s_nfc(6 downto 1), 7) - 1;
                end if;
                if s_ncc /= 0 then
                    s_ncm1 <= s_ncc - 1;
                end if;
                s_st  <= to_unsigned(1, 4);
            else
                case to_integer(s_st) is
                    when 1 =>
                        -- Height 5 .. 87 sixteenths of a cell; Floor 0 .. 192; Shade 3 .. 24; Video 0 .. 32;
                        -- Wave 0 .. 24 sixteenths of a cell
                        v_w  := resize(s_g12(12 downto 3) & "000000", 17) + resize(s_g12(12 downto 3) & "0000", 17)
                                + resize(s_g12(12 downto 3) & '0', 17) + resize(s_g12(12 downto 3), 17);
                        s_hs <= v_w(16 downto 10) + 5;
                        s_floor <= s_h3(9 downto 2) - resize(s_h3(9 downto 4), 8);
                        v_w  := resize(s_h2 & "0000", 17) + resize(s_h2 & "00", 17) + resize(s_h2 & '0', 17);
                        s_fb <= v_w(14 downto 10) + 3;
                        s_gain <= resize(s_h6(9 downto 5), 6) + resize(s_h6(9 downto 9), 6);
                        s_pm  <= s_h5(9 downto 7);
                        s_wa5 <= s_h4(9 downto 5) - resize(s_h4(9 downto 7), 5);
                        s_st  <= to_unsigned(2, 4);
                    when 2 =>
                        s_cwm1 <= s_szq(17 downto 12);
                        s_chm1 <= s_szq(11 downto 6);
                        s_wsx  <= s_szq(5 downto 3);
                        s_wsy  <= s_szq(2 downto 0);
                        s_st   <= to_unsigned(3, 4);
                    when 3 =>
                        s_cwm2 <= s_cwm1 - 1;
                        s_ch7  <= resize(s_chm1, 7) + 1;
                        case to_integer(s_wsx) is
                            when 3      => s_wwm1 <= to_unsigned(7, 6);
                            when 4      => s_wwm1 <= to_unsigned(15, 6);
                            when 5      => s_wwm1 <= to_unsigned(31, 6);
                            when others => s_wwm1 <= to_unsigned(63, 6);
                        end case;
                        case to_integer(s_wsy) is
                            when 2      => s_whm1 <= to_unsigned(3, 6);
                            when 3      => s_whm1 <= to_unsigned(7, 6);
                            when 4      => s_whm1 <= to_unsigned(15, 6);
                            when 5      => s_whm1 <= to_unsigned(31, 6);
                            when others => s_whm1 <= to_unsigned(63, 6);
                        end case;
                        -- the windows: an eighth in from each side of each half of the cell
                        v_cw := resize(s_cwm1, 7) + 1;
                        s_wa <= shift_right(v_cw, 3);
                        s_wb <= shift_right(v_cw, 1) - shift_right(v_cw, 3);
                        s_wc <= shift_right(v_cw, 1) + shift_right(v_cw, 3);
                        s_wd <= v_cw - shift_right(v_cw, 3);
                        s_st <= to_unsigned(4, 4);
                    when 4 =>
                        -- 7 cells; Height x cell; Wave x cell
                        s_hmax <= resize(s_ch7 & "000", 9) - resize(s_ch7, 9);
                        s_hpl  <= f_mul(signed('0' & s_ch7), s_hs(3 downto 0));
                        s_hph  <= f_mul(signed('0' & s_ch7), s_hs(6 downto 4));
                        s_awq  <= f_mul(signed('0' & s_ch7), s_wa5);
                        s_st   <= to_unsigned(5, 4);
                    when 5 =>
                        v_p   := resize(s_hpl, 16) + shift_left(resize(s_hph, 16), 4);
                        s_hp  <= unsigned(v_p(12 downto 4));
                        s_awp <= unsigned(s_awq(10 downto 4));
                        s_st  <= to_unsigned(6, 4);
                    when 6 =>
                        s_fgo   <= '1';
                        s_ready <= '1';
                        s_st    <= to_unsigned(0, 4);
                    when others =>
                        null;
                end case;
            end if;
        end if;
    end process;

end architecture blocks;
