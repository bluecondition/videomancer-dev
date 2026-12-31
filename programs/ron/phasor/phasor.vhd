-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Phasor
-- Author:              czartroniks
--
-- Motion without movement. The picture's detail is split into quadrature
-- pairs (an even part D and its 90-degree partner Q) at three horizontal
-- scales and two vertical scales. The output is the picture with D replaced
-- by D cos(phi) + s Q sin(phi): turning phi steadily makes every edge appear
-- to flow in the direction s while nothing actually travels (Freeman, Adelson
-- and Heeger 1991). Colour fringes are the same rotation at other phases.
--
-- Engine:
--   line c   the picture is one line late (a 1-line luma buffer), so the
--            vertical pair can look one line each way
--   band 1   pixel rate      |  each band is a matched pair on a 7-sample
--   band 2   1/4 rate (box4) |  window at its own rate:
--   band 3   1/16 rate       |    D = (2 x0 - x-2 - x+2) / 4
--                            |    Q = (14 (x-1 - x+1) - 3 (x-3 - x+3)) / 32
--   vertical 3 lines of half-width luma: D = (2c - u - d)/4, Q = (u - d)/8
--   vertical coarse: the same 7-sample pair on rows 18 virtual lines high,
--            from a store of the whole picture (59 rows x 60 / 40 / 45
--            columns); a row goes to a slot the display has left, so every
--            sample of a pair comes from the field before
--   Bands 2 and 3 and the coarse vertical one come back to pixel rate
--   through linear interpolators.
--   Band samples are signed, in units of 4 video codes; flat areas give
--   exactly zero, so they stay exactly still.
--   One CORDIC rotation of (D_total, Q_steered) by the per-pixel phase; a
--   negative field turns the phase the other way.
--   Output: [1 2 1]/4 on Y, U, V and a luma ceiling (HD HDMI conditioning).
--
-- Arithmetic is written for the iCE40 logic cell: every product is a chain
-- of add rows (f_mul), a subtrahend is stored inverted where its register is
-- free to, and nothing is added to a shifted copy of itself.
--
-- Latency: 112 clocks in every mode (plus one line: the picture sits one line
-- low and its first line is black). processing_delay_clks = 112.
--
-- Register map:
--   registers_in(0)    K1 Twist     0..4 turns of phase across the screen
--   registers_in(1)    K2 Field     Pan / Part / Zoom / Swirl / Shear / Luma
--   registers_in(2)    K3 Angle     turns the field's direction, one whole turn
--   registers_in(3)    K4 Spectrum  colour fringes
--   registers_in(4)    K5 Flow      bipolar turn rate, still at centre
--   registers_in(5)    K6 Video     body level (0 = detail on grey)
--   registers_in(6)(0) S7  Motion   Smooth / Step (four jumps a turn)
--   registers_in(6)(1) S8  Bands    Linked / Counter (coarse band reversed)
--   registers_in(6)(2) S9  Lines    Relief / Neon
--   registers_in(6)(3) S10 Way      Out / Cross (sideways part reversed)
--   registers_in(6)(4) S11 Source   Video / Osc
--   registers_in(7)    P12 Depth    how deep the turning reaches + drive
--   registers_in(8)    timing ID (3 downto 0)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture phasor of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 112;

    -- Alignment. "cN" = a register that
    -- holds pixel k N clocks after data_in carried it.
    constant C_N_B1 : natural := 77;   -- band-1 ring          c11 -> c90
    constant C_R_B2 : natural := 15;   -- band-2 ring, in 1/4-rate ticks
    constant C_N_RV : natural := 81;   -- vertical ring: c8 -> c91
    constant C_N_Y  : natural := 89;   -- main luma ring       c3  -> c94
    constant C_N_UV : natural := 98;   -- chroma + sync ring   c2  -> c102
    constant C_N_BD : natural := 5;    -- body ring            c96 -> c103
    constant C_LS   : natural := 88;   -- line start -> phase accumulator (c93)

    -- CORDIC direction bits for the residual angle (idx - 32) * 360/256 deg,
    -- bit j = iteration j + 1 (rotate by atan 2^-(j+1)); gain 1.1642.
    type t_sig is array (0 to 63) of std_logic_vector(4 downto 0);
    constant C_SIG : t_sig := (
        "01000", "11000", "11000", "11000", "00100", "00100", "10100", "10100",
        "10100", "01100", "01100", "11100", "11100", "11100", "00010", "00010",
        "10010", "10010", "10010", "01010", "01010", "11010", "11010", "11010",
        "00110", "00110", "10110", "10110", "10110", "01110", "01110", "11110",
        "00001", "00001", "10001", "10001", "01001", "01001", "01001", "11001",
        "11001", "00101", "00101", "00101", "10101", "10101", "01101", "01101",
        "01101", "11101", "11101", "00011", "00011", "00011", "10011", "10011",
        "01011", "01011", "01011", "11011", "11011", "00111", "00111", "00111");

    -- cosine over a quarter turn in 64 steps, 0 .. 32
    type t_cos is array (0 to 64) of integer range 0 to 32;
    constant C_COS : t_cos := (
        32, 32, 32, 32, 32, 32, 32, 32, 31, 31, 31, 31, 31, 30, 30, 30,
        30, 29, 29, 29, 28, 28, 27, 27, 27, 26, 26, 25, 25, 24, 24, 23,
        23, 22, 21, 21, 20, 20, 19, 18, 18, 17, 16, 16, 15, 14, 14, 13,
        12, 12, 11, 10, 9, 9, 8, 7, 6, 5, 5, 4, 3, 2, 2, 1,
        0);

    -- Neon's pedestal: 414 at full Video, down to black with it
    type t_ped is array (0 to 31) of integer range 0 to 511;
    function f_ped return t_ped is
        variable r : t_ped;
    begin
        for i in 0 to 31 loop
            if i < 16 then
                r(i) := (414 * i + 8) / 16;
            else
                r(i) := 414;
            end if;
        end loop;
        return r;
    end function;
    constant C_PED : t_ped := f_ped;

    -- Coarse up/down band: the weights of the eight rows r-3 .. r+4 for a
    -- line that sits f/16 of the way from row r to row r+1, for 2 D (lane 0)
    -- and 2 Q (lane 1), in 1/128. Each lane sums to zero.
    type t_cw is array (0 to 255) of std_logic_vector(15 downto 0);
    function f_cw return t_cw is
        variable r : t_cw;
        variable w, a, k, v : integer;
    begin
        for i in 0 to 255 loop
            v := 0;
            for t in 0 to 1 loop
                a := (i / 16) mod 8 - t;            -- tap 0 .. 6 of this row's pair
                if t = 0 then
                    w := 16 - (i mod 16);
                else
                    w := i mod 16;
                end if;
                k := 0;
                if i < 128 then
                    if a = 1 or a = 5 then k := -4 * w; end if;
                    if a = 3 then k := 8 * w; end if;
                else
                    if a = 0 then k := -((3 * w + 1) / 2); end if;
                    if a = 2 then k := 7 * w; end if;
                    if a = 4 then k := -7 * w; end if;
                    if a = 6 then k := (3 * w + 1) / 2; end if;
                end if;
                v := v + k;
            end loop;
            r(i) := std_logic_vector(to_signed(v, 16));
        end loop;
        return r;
    end function;
    constant C_CW : t_cw := f_cw;

    ---------------------------------------------------------------------------
    -- Helpers
    ---------------------------------------------------------------------------
    -- a (signed) x g (unsigned), the full product. One add row per bit of g,
    -- and a clear bit bypasses its row inside the row's own LUT, so a row is
    -- one logic cell a bit (an inferred "*" costs about twice that).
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

    -- a + b + 1 on one carry chain (a - c when b = not c)
    function f_add1(a, b : signed) return signed is
        variable x, y, s : signed(a'length downto 0);
    begin
        x := a & '1';
        y := b & '1';
        s := x + y;
        return s(a'length downto 1);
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

    -- -v when c = '1' (as not (v - 1): a constant operand keeps it one chain)
    function f_cneg(v : signed; c : std_logic) return signed is
        variable a : signed(v'length - 1 downto 0);
    begin
        a := v;
        if c = '1' then
            return not (a - 1);
        end if;
        return a;
    end function;

    -- an inverted unsigned value, extended with ones to n bits
    -- (= not of the zero-extended value)
    function f_nx(u : unsigned; n : natural) return signed is
        variable r : signed(n - 1 downto 0) := (others => '1');
    begin
        r(u'length - 1 downto 0) := signed(u);
        return r;
    end function;

    -- saturate to n bits by looking at the top bits only
    function f_sat(v : signed; n : natural) return signed is
        variable a  : signed(v'length - 1 downto 0);
        variable r  : signed(n - 1 downto 0);
        variable ok : boolean;
    begin
        a  := v;
        ok := true;
        for i in n - 1 to a'high - 1 loop
            if a(i) /= a(a'high) then
                ok := false;
            end if;
        end loop;
        if ok then
            r := a(n - 1 downto 0);
        else
            r := (others => not a(a'high));
            r(n - 1) := a(a'high);
        end if;
        return r;
    end function;

    -- a held knob follows once it is 4 or more counts away (nh = not hold)
    function f_move(k, nh : unsigned(9 downto 0)) return boolean is
        variable d : signed(10 downto 0);
        variable e : boolean;
    begin
        d := f_add1(signed(resize(k, 11)), f_nx(nh, 11));
        e := true;
        for i in 2 to 9 loop
            if d(i) /= d(10) then
                e := false;
            end if;
        end loop;
        return not e;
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

    -- coarse rows (18 virtual lines) per field line, Q16
    function f_cdv(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(16185, 14);  -- 480i
            when 4          => return to_unsigned(8192, 14);   -- 480p
            when 8          => return to_unsigned(13653, 14);  -- 576i
            when 12         => return to_unsigned(6827, 14);   -- 576p
            when 5 | 6 | 14 => return to_unsigned(5461, 14);   -- 720p
            when 1 | 2 | 10 => return to_unsigned(7282, 14);   -- 1080i
            when others     => return to_unsigned(3641, 14);   -- 1080p
        end case;
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_ram8  is array (0 to 4095) of std_logic_vector(7 downto 0);
    signal r_cs  : t_ram8 := (others => (others => '0'));    -- the coarse picture: 64 row slots x 64 columns
    signal s_cs_q : std_logic_vector(7 downto 0) := (others => '0');
    type t_ramy  is array (0 to 2047) of std_logic_vector(9 downto 0);
    type t_ramu  is array (0 to 1023) of std_logic_vector(7 downto 0);
    type t_ram16 is array (0 to 255) of std_logic_vector(15 downto 0);
    type t_ram32 is array (0 to 255) of std_logic_vector(31 downto 0);

    signal r_yl  : t_ramy;     -- luma, one line
    signal r_ul  : t_ramu;     -- half-width luma, the line before that
    signal r_b1  : t_ram16;    -- band 1 D,Q alignment
    signal r_b2  : t_ram32;    -- band 2 D,Q + field luma alignment (1/4 rate)
    signal r_rv  : t_ram16;    -- vertical D,Q alignment (half rate)
    signal r_ym  : t_ram16;    -- main luma alignment
    signal r_ua  : t_ram16;    -- U + syncs
    signal r_va  : t_ram16;    -- V
    signal r_bd  : t_ram16;    -- body term alignment
    signal r_cf  : t_ram16;    -- coarse picture: one-pole filter down each column

    signal s_yl_q : std_logic_vector(9 downto 0)  := (others => '0');
    signal s_ul_q : std_logic_vector(7 downto 0)  := (others => '0');
    signal s_b1_q : std_logic_vector(15 downto 0) := (others => '0');
    signal s_b2_q : std_logic_vector(31 downto 0) := (others => '0');
    signal s_rv_q : std_logic_vector(15 downto 0) := (others => '0');
    signal s_ym_q : std_logic_vector(15 downto 0) := (others => '0');
    signal s_ua_q : std_logic_vector(15 downto 0) := (others => '0');
    signal s_va_q : std_logic_vector(15 downto 0) := (others => '0');
    signal s_bd_q : std_logic_vector(15 downto 0) := (others => '0');
    signal s_cf_q : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_yl : signal is true;
    attribute no_rw_check of r_ul : signal is true;
    attribute no_rw_check of r_b1 : signal is true;
    attribute no_rw_check of r_b2 : signal is true;
    attribute no_rw_check of r_rv : signal is true;
    attribute no_rw_check of r_ym : signal is true;
    attribute no_rw_check of r_ua : signal is true;
    attribute no_rw_check of r_va : signal is true;
    attribute no_rw_check of r_bd : signal is true;
    attribute no_rw_check of r_cs : signal is true;   -- written in the slot of a row the display left
    attribute no_rw_check of r_cf : signal is true;   -- read first, written four clocks later

    ---------------------------------------------------------------------------
    -- Controls. No register here starts at '1': an iCE40 flip-flop powers up
    -- at 0, and a '1' start costs an inverter each side of it.
    ---------------------------------------------------------------------------
    signal s_tid     : std_logic_vector(3 downto 0) := (others => '0');
    signal s_is_sd   : std_logic := '0';
    signal s_is_720  : std_logic := '0';
    signal s_vstep_x : unsigned(2 downto 0) := (others => '0');
    signal s_vstep_y : unsigned(11 downto 0) := (others => '0');
    signal s_ncx     : signed(13 downto 0) := (others => '0');
    signal s_tk_top  : unsigned(11 downto 0) := (others => '0');

    signal s_tk    : unsigned(11 downto 0) := (others => '0');
    signal s_tick  : std_logic := '0';
    signal s_fa    : signed(19 downto 0) := (others => '0');
    signal s_finc  : signed(10 downto 0) := (others => '0');

    signal s_fld   : std_logic := '0';
    signal s_seq   : std_logic_vector(1 to 11) := (others => '0');
    signal s_cv    : std_logic := '0';
    signal s_nh_p, s_nh_k2, s_nh_k3, s_nh_k4, s_nh_k6 : unsigned(9 downto 0) := (others => '0');
    signal s_l_k1  : unsigned(9 downto 0) := (others => '0');
    signal s_sw    : std_logic_vector(4 downto 0) := (others => '0');

    signal s_mode  : unsigned(2 downto 0) := (others => '0');
    signal s_g2    : unsigned(3 downto 0) := (others => '0');
    signal s_g3    : unsigned(3 downto 0) := (others => '0');
    signal s_gd    : unsigned(5 downto 0) := (others => '0');
    signal s_mk    : unsigned(4 downto 0) := (others => '0');
    signal s_vid   : unsigned(4 downto 0) := (others => '0');
    signal s_vidc  : unsigned(3 downto 0) := (others => '0');
    signal s_av    : unsigned(3 downto 0) := (others => '0');   -- share of the up/down detail, eighths
    signal s_ah    : unsigned(3 downto 0) := (others => '0');   -- share of the sideways detail
    signal s_th    : unsigned(7 downto 0) := (others => '0');   -- the direction, 256 a turn
    signal s_ti    : unsigned(6 downto 0) := (others => '0');
    signal s_tq, s_cm, s_sm : unsigned(5 downto 0) := (others => '0');   -- |cos|, |sin|, 0 .. 32
    signal s_mg, s_ms : unsigned(3 downto 0) := (others => '0');
    signal s_g2d, s_g3d, s_gvd : unsigned(3 downto 0) := (others => '0');  -- gains of the D lanes
    signal s_ped   : unsigned(8 downto 0) := (others => '0');
    signal s_phi   : unsigned(15 downto 0) := (others => '0');
    signal s_ph0   : unsigned(7 downto 0) := (others => '0');
    signal s_ph_step : unsigned(12 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Input side
    ---------------------------------------------------------------------------
    signal s1_y, s1_u, s1_v : unsigned(9 downto 0) := (others => '0');
    signal s1_avid, s1_hs, s1_vs, s1_fn : std_logic := '0';
    signal s2_y, s2_u, s2_v : unsigned(9 downto 0) := (others => '0');
    signal s2_avid, s2_hs, s2_vs, s2_fn : std_logic := '0';
    signal s3_y    : unsigned(9 downto 0) := (others => '0');
    signal s3_avid, s4_avid : std_logic := '0';
    signal s_xa, s_xa_d1, s_xa_d2 : unsigned(10 downto 0) := (others => '0');
    signal s_c_y   : unsigned(9 downto 0) := (others => '0');
    signal s_p8    : unsigned(7 downto 0) := (others => '0');
    signal s_p_first : std_logic := '0';

    signal s_nav   : unsigned(10 downto 0) := (others => '0');
    signal s_ln    : unsigned(1 downto 0) := (others => '0');
    signal s_vx    : unsigned(12 downto 0) := (others => '0');
    signal s_vy    : unsigned(18 downto 0) := (others => '0');

    signal s_osc_y, s_osc_u, s_osc_v : unsigned(9 downto 0) := (others => '0');

    -- per-line field terms, sign and size (0..31)
    signal s_ry_s, s_sh_s : std_logic := '0';
    signal s_ry_m, s_sh_m : unsigned(4 downto 0) := (others => '0');

    -- vertical pair
    signal s_hu0   : unsigned(7 downto 0) := (others => '0');
    signal s_pc_e, s_pd_e : unsigned(7 downto 0) := (others => '0');
    signal s_hc, s_hd, s_hu : unsigned(7 downto 0) := (others => '0');
    signal s_hv    : std_logic := '0';
    signal s_hi    : unsigned(9 downto 0) := (others => '0');
    signal s_va_ns : unsigned(8 downto 0) := (others => '0');
    signal s_va_o  : signed(8 downto 0) := (others => '0');
    signal s_va_c  : unsigned(7 downto 0) := (others => '0');
    signal s_vb_d9 : signed(8 downto 0) := (others => '0');
    signal s_vb_q  : signed(7 downto 0) := (others => '0');
    signal s_dvg, s_qvg : signed(7 downto 0) := (others => '0');
    signal s_rv_d, s_rv_qq : signed(7 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Filter bank
    ---------------------------------------------------------------------------
    type t_u8x3  is array (0 to 2) of unsigned(7 downto 0);
    type t_s9x3  is array (0 to 2) of signed(8 downto 0);
    type t_s10x3 is array (0 to 2) of signed(9 downto 0);
    signal s_bx  : t_u8x3;
    signal s_bce, s_bfi, s_bvo, s_bfo : std_logic_vector(0 to 2) := (others => '0');
    signal s_d9  : t_s9x3;                                   -- 2 D, held
    signal s_q10 : t_s10x3 := (others => (others => '0'));   -- 2 Q
    signal s_nt5 : t_u8x3;                                   -- not (sample 1 before the centre)
    signal s_bd0, s_bq0 : signed(7 downto 0) := (others => '0');
    signal s_bdm   : signed(9 downto 0) := (others => '0');
    signal s_bqm   : signed(7 downto 0) := (others => '0');

    signal s_d1_acc : unsigned(9 downto 0) := (others => '0');
    signal s_d1_cnt : unsigned(1 downto 0) := (others => '0');
    signal s_d1_pf  : std_logic := '0';
    signal s_l1     : unsigned(7 downto 0) := (others => '0');
    signal s_l1_v, s_l1_f : std_logic := '0';
    signal s_d2_acc : unsigned(9 downto 0) := (others => '0');
    signal s_d2_cnt : unsigned(1 downto 0) := (others => '0');
    signal s_d2_pf  : std_logic := '0';
    signal s_l2     : unsigned(7 downto 0) := (others => '0');
    signal s_l2_v, s_l2_f : std_logic := '0';

    signal s_wp    : unsigned(7 downto 0) := (others => '0');
    signal s_b1_d, s_b1_qq : signed(7 downto 0) := (others => '0');
    signal s_w2    : unsigned(7 downto 0) := (others => '0');
    signal s_b2_vs : std_logic_vector(1 to 6) := (others => '0');
    signal s_b2_o  : std_logic_vector(19 downto 0) := (others => '0');
    signal s_b2_u  : signed(8 downto 0) := (others => '0');
    signal s_b3_vs : std_logic_vector(1 to 3) := (others => '0');

    -- band gains and the interpolators back to pixel rate (lane 0 = D, 1 = Q)
    type t_s9x2  is array (0 to 1) of signed(8 downto 0);
    type t_s10x2 is array (0 to 1) of signed(9 downto 0);
    type t_s11x2 is array (0 to 1) of signed(10 downto 0);
    type t_s12x2 is array (0 to 1) of signed(11 downto 0);
    signal s_g2x, s_g3x : t_s9x2 := (others => (others => '0'));
    signal s_g2_v, s_g2_f, s_g3_v, s_g3_f : std_logic := '0';
    signal s_i2_np : t_s9x2 := (others => (others => '0'));
    signal s_i2_dl : t_s10x2 := (others => (others => '0'));
    signal s_i2_ac : t_s11x2 := (others => (others => '0'));
    signal s_m3_np : t_s9x2 := (others => (others => '0'));
    signal s_m3_dl : t_s10x2 := (others => (others => '0'));
    signal s_m3_ac : t_s11x2 := (others => (others => '0'));
    signal s_m3_sub : unsigned(1 downto 0) := (others => '0');
    signal s_m3_t1 : std_logic := '0';
    signal s_p3_np : t_s10x2 := (others => (others => '0'));
    signal s_p3_dl : t_s11x2 := (others => (others => '0'));
    signal s_p3_ac : t_s12x2 := (others => (others => '0'));

    ---------------------------------------------------------------------------
    -- Fields, phase
    ---------------------------------------------------------------------------
    signal s_rxr   : signed(13 downto 0) := (others => '0');
    signal s_f1_a, s_f1_b : signed(5 downto 0) := (others => '0');      -- the field before the turn
    signal s_f2_ac, s_f2_as, s_f2_bc, s_f2_bs : signed(11 downto 0) := (others => '0');
    signal s_f3_h, s_f3_v : signed(11 downto 0) := (others => '0');
    signal s_fh_s, s_fv_s : std_logic := '0';
    signal s_fh_m, s_fv_m : unsigned(4 downto 0) := (others => '0');
    signal s_lsc   : unsigned(6 downto 0) := (others => '0');
    signal s_ph    : unsigned(19 downto 0) := (others => '0');
    signal s_quad  : std_logic_vector(1 downto 0) := "00";
    signal s_sg1, s_sg2, s_sg3, s_sg4, s_sg5, s_sg6 : std_logic_vector(4 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Coarse up/down band
    ---------------------------------------------------------------------------
    signal s_cdv   : unsigned(13 downto 0) := (others => '0');
    signal s_ck    : unsigned(1 downto 0) := (others => '0');
    signal s_cvv   : unsigned(21 downto 0) := (others => '0');          -- row.fraction of this line
    signal s_c1st, s_ccap : std_logic := '0';
    signal s_cbr, s_cbw : unsigned(5 downto 0) := (others => '0');      -- first slot of the shown / the new picture
    signal s_crl, s_crm, s_csl : unsigned(5 downto 0) := (others => '0');
    signal s_cwi   : unsigned(6 downto 0) := (others => '0');
    signal s_cl2   : unsigned(7 downto 0) := (others => '0');
    signal s_cwx   : unsigned(8 downto 0) := (others => '0');
    signal s_cwc   : unsigned(5 downto 0) := (others => '0');
    signal s_ct    : std_logic_vector(1 to 6) := (others => '0');
    signal s_cfo, s_cfn : unsigned(11 downto 0) := (others => '0');
    signal s_cfd   : signed(12 downto 0) := (others => '0');
    signal s_csd   : std_logic_vector(7 downto 0) := (others => '0');
    signal s_cs_we : std_logic := '0';
    signal s_cwa   : unsigned(11 downto 0) := (others => '0');
    -- reader
    signal s_cr    : signed(6 downto 0) := (others => '0');
    signal s_cfr   : unsigned(3 downto 0) := (others => '0');
    signal s_von, s_vfst : std_logic := '0';
    signal s_vsl   : unsigned(4 downto 0) := (others => '0');
    signal s_vcol  : unsigned(5 downto 0) := (others => '0');
    signal s_iv    : std_logic_vector(1 to 9) := (others => '0');       -- item valid
    type t_u4x3 is array (1 to 3) of unsigned(3 downto 0);
    signal s_it    : t_u4x3 := (others => (others => '0'));             -- item: lane & row
    signal s_i0, s_i7, s_il : std_logic_vector(4 to 9) := (others => '0');
    signal s_vrn   : signed(7 downto 0) := (others => '0');
    signal s_vrc   : unsigned(5 downto 0) := (others => '0');
    signal s_vra   : unsigned(11 downto 0) := (others => '0');
    signal s_vwa   : unsigned(7 downto 0) := (others => '0');
    signal s_vwq, s_vw : std_logic_vector(15 downto 0) := (others => '0');
    signal s_vx8   : unsigned(7 downto 0) := (others => '0');
    signal s_vml, s_vmh : signed(12 downto 0) := (others => '0');
    signal s_vmp, s_vac : signed(16 downto 0) := (others => '0');
    signal s_vl    : t_s9x2 := (others => (others => '0'));
    signal s_vnp   : t_s9x2 := (others => (others => '0'));
    signal s_vdl   : t_s10x2 := (others => (others => '0'));
    type t_s14x2 is array (0 to 1) of signed(13 downto 0);
    signal s_vi    : t_s14x2 := (others => (others => '0'));
    signal s_vd    : signed(9 downto 0) := (others => '0');
    signal s_vq    : signed(10 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Mixer
    ---------------------------------------------------------------------------
    signal s_m1_d, s_m1_q : signed(9 downto 0) := (others => '0');
    signal s_m2_d, s_m2_q : signed(10 downto 0) := (others => '0');
    signal s_mh    : signed(15 downto 0) := (others => '0');
    signal s_mv    : signed(15 downto 0) := (others => '0');
    signal s_m3_d  : signed(10 downto 0) := (others => '0');
    signal s_qsub, s_sgn1 : std_logic := '0';
    signal s_m4_q  : signed(10 downto 0) := (others => '0');
    signal s_m4_nd : signed(9 downto 0) := (others => '0');
    signal s_ymc   : signed(10 downto 0) := (others => '0');
    signal s_body_in : signed(12 downto 0) := (others => '0');
    signal s_body_m  : signed(12 downto 0) := (others => '0');
    signal s_bodyp   : signed(13 downto 0) := (others => '0');
    signal s_cx0, s_cy0, s_cx1, s_cy1, s_cx2, s_cy2 : signed(11 downto 0) := (others => '0');
    signal s_cx3, s_cy3, s_cx4, s_cy4, s_cx5, s_cy5 : signed(11 downto 0) := (others => '0');
    signal s_pn    : signed(12 downto 0) := (others => '0');
    signal s_rn    : signed(11 downto 0) := (others => '0');
    signal s_pd_lo, s_pd_hi : signed(15 downto 0) := (others => '0');
    signal s_e1, s_h1 : signed(12 downto 0) := (others => '0');
    signal s_pd3   : signed(16 downto 0) := (others => '0');
    signal s_ek, s_nhk : signed(17 downto 0) := (others => '0');
    signal s_uo_r, s_vo_r : unsigned(9 downto 0) := (others => '0');
    signal s_ub, s_vb : signed(9 downto 0) := (others => '0');
    signal s_ys, s_us, s_vs : signed(15 downto 0) := (others => '0');
    signal s_yo2, s_uo, s_vo : unsigned(9 downto 0) := (others => '0');
    signal s_w1y, s_w2y : unsigned(9 downto 0) := (others => '0');
    signal s_fy, s_fu2, s_fv2 : unsigned(9 downto 0) := (others => '0');
    type t_u10x4 is array (1 to 4) of unsigned(9 downto 0);
    type t_u10x3 is array (1 to 3) of unsigned(9 downto 0);
    type t_u12x6 is array (0 to 5) of unsigned(11 downto 0);
    signal s_fyd : t_u10x4 := (others => (others => '0'));
    signal s_cxu, s_cxv : t_u10x3 := (others => (others => '0'));
    signal s_cqu, s_cqv : t_u12x6 := (others => (others => '0'));

    -- syncs: ring output (c102) then c103 .. c107
    type t_sy is array (102 to 111) of std_logic_vector(4 downto 0);  -- fl avid fn vs hs
    signal s_sy : t_sy := (others => (others => '0'));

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
            s_cdv <= f_cdv(s_tid);
            case to_integer(unsigned(s_tid)) is
                when 0 | 8                        => s_ck <= "01";
                when 4 | 12 | 5 | 6 | 14 | 1 | 2 | 10 => s_ck <= "10";
                when others                       => s_ck <= "11";
            end case;
            -- s_ncx = -(half width + 86 pixels) in s_vx units: the fields are
            -- made 86 pixels ahead of the mixer
            case to_integer(unsigned(s_tid)) is
                when 0 | 4 | 8 | 12 =>
                    s_is_sd <= '1'; s_is_720 <= '0';
                    s_vstep_x <= "100"; s_ncx <= to_signed(-1784, 14);
                when 5 | 6 | 14 =>
                    s_is_sd <= '0'; s_is_720 <= '1';
                    s_vstep_x <= "011"; s_ncx <= to_signed(-2178, 14);
                when others =>
                    s_is_sd <= '0'; s_is_720 <= '0';
                    s_vstep_x <= "010"; s_ncx <= to_signed(-2092, 14);
            end case;
            -- flow tick, about 18.1 kHz whatever the pixel clock
            case to_integer(unsigned(s_tid)) is
                when 0 | 8  => s_tk_top <= to_unsigned(744, 12);    -- 13.5 MHz
                when 4 | 12 => s_tk_top <= to_unsigned(1488, 12);   -- 27 MHz
                when others => s_tk_top <= to_unsigned(4095, 12);   -- 74.25 MHz
            end case;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Flow: the frame phase turns in real time, 20 bits a turn
    ---------------------------------------------------------------------------
    p_flow : process(clk)
    begin
        if rising_edge(clk) then
            if s_tk = 0 then
                s_tk   <= s_tk_top;
                s_tick <= '1';
            else
                s_tk   <= s_tk - 1;
                s_tick <= '0';
            end if;
            if s_tick = '1' then
                s_fa <= s_fa + resize(s_finc, 20);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Per-field control decode (in vertical blanking)
    ---------------------------------------------------------------------------
    p_ctl : process(clk)
        variable v_k   : unsigned(9 downto 0);
        variable v_d   : signed(10 downto 0);
        variable v_bb  : signed(10 downto 0);
        variable v_x   : unsigned(4 downto 0);
        variable v_b   : unsigned(5 downto 0);
        variable v_m   : unsigned(10 downto 0);
        variable v_z   : unsigned(12 downto 0);
        variable v_s, v_e : unsigned(12 downto 0);
        variable v_phq : unsigned(15 downto 0);
        variable v_gp  : signed(8 downto 0);
    begin
        if rising_edge(clk) then
            s_seq <= s_fld & s_seq(1 to 10);
            s_tq  <= to_unsigned(C_COS(to_integer(s_ti)), 6);
            v_gp  := f_mul(signed('0' & s_mg), s_ms);

            -- step 0: latch the knobs; the stepped ones hold inside +-3 counts
            if s_fld = '1' then
                v_k := unsigned(registers_in(7));
                if s_cv = '0' or f_move(v_k, s_nh_p) then s_nh_p <= not v_k; end if;
                v_k := unsigned(registers_in(1));
                if s_cv = '0' or f_move(v_k, s_nh_k2) then s_nh_k2 <= not v_k; end if;
                v_k := unsigned(registers_in(2));
                if s_cv = '0' or f_move(v_k, s_nh_k3) then s_nh_k3 <= not v_k; end if;
                v_k := unsigned(registers_in(3));
                if s_cv = '0' or f_move(v_k, s_nh_k4) then s_nh_k4 <= not v_k; end if;
                v_k := unsigned(registers_in(5));
                if s_cv = '0' or f_move(v_k, s_nh_k6) then s_nh_k6 <= not v_k; end if;
                s_cv   <= '1';
                s_l_k1 <= unsigned(registers_in(0));
                s_sw   <= registers_in(6)(4 downto 0);
                -- Flow: still inside +-16 of centre, then 16 units a count
                v_d := signed('0' & unsigned(registers_in(4))) - to_signed(512, 11);
                v_bb := (others => not v_d(10));
                v_bb(4 downto 0) := "10000";
                if v_d(10 downto 4) = "0000000" or v_d(10 downto 4) = "1111111" then
                    s_finc <= (others => '0');
                else
                    s_finc <= v_d + v_bb;
                end if;
            end if;

            -- step 1
            if s_seq(1) = '1' then
                -- Depth: band 2 over the first 3/8, band 3 over the next 3/8,
                -- the drive all the way with a lift over the last quarter
                v_k := not s_nh_p;
                v_x := v_k(9 downto 5);
                if v_x > 12 then s_g2 <= to_unsigned(12, 4); else s_g2 <= v_x(3 downto 0); end if;
                if v_x < 12 then
                    s_g3 <= (others => '0');
                elsif v_x > 24 then
                    s_g3 <= to_unsigned(12, 4);
                else
                    v_x := v_x - 12;
                    s_g3 <= v_x(3 downto 0);
                end if;
                v_b := to_unsigned(14, 6) + resize(v_k(9 downto 7), 6);
                if v_k(9 downto 8) = "11" then
                    v_b := v_b + resize(v_k(7 downto 4), 6);
                end if;
                s_gd <= v_b;
                -- Video
                v_k := not s_nh_k6;
                v_m := resize(v_k, 11) + 32;
                s_vid <= v_m(10 downto 6);
                v_m := resize(v_k, 11) + 64;
                s_vidc <= v_m(10 downto 7);
                -- Spectrum
                v_k := not s_nh_k4;
                s_mk <= v_k(9 downto 5);
                -- Field (the default is the first choice: its label number 0
                -- and the knob's bottom end are the same value)
                v_k := not s_nh_k2;
                v_z := resize(v_k & "00", 13) + resize(v_k & '0', 13);
                s_mode <= v_z(12 downto 10);
                -- Twist: phase step per pixel = K1 x 2 / 3 / 5 (1920 / 1280 / 720 wide)
                if s_is_sd = '1' then
                    v_s := resize(s_l_k1 & "00", 13);
                else
                    v_s := resize(s_l_k1 & '0', 13);
                end if;
                if s_is_sd = '1' or s_is_720 = '1' then
                    v_e := resize(s_l_k1, 13);
                else
                    v_e := (others => '0');
                end if;
                s_ph_step <= v_s + v_e;
                s_phi <= unsigned(s_fa(19 downto 4));
            end if;

            -- step 2: phase at the left edge (the twist turns about the centre),
            -- with the CORDIC's half-quadrant offset
            if s_seq(2) = '1' then
                v_phq := s_phi;
                if s_sw(0) = '1' then
                    v_phq(13 downto 0) := (others => '0');
                end if;
                v_phq := v_phq - (s_l_k1(8 downto 0) & "0000000") + to_unsigned(8192, 16);
                s_ph0 <= v_phq(15 downto 8);
                -- the level the body sits on (less the black level): Neon a
                -- little lower, its lines only ever add, and down with Video
                if s_sw(2) = '1' then
                    s_ped <= to_unsigned(C_PED(to_integer(s_vid)), 9);
                else
                    s_ped <= to_unsigned(438, 9);
                end if;
                -- Angle: one whole turn; Swirl is Zoom a quarter turn on
                v_k := not s_nh_k3;
                if s_mode = 3 then
                    s_th <= v_k(9 downto 2) + 64;
                else
                    s_th <= v_k(9 downto 2);
                end if;
            end if;

            -- steps 3 .. 6: |cos| and |sin| of the direction, one table
            if s_seq(3) = '1' then
                if s_th(6) = '0' then
                    s_ti <= '0' & s_th(5 downto 0);
                else
                    s_ti <= to_unsigned(64, 7) - s_th(5 downto 0);
                end if;
            end if;
            if s_seq(4) = '1' then
                if s_th(6) = '1' then
                    s_ti <= '0' & s_th(5 downto 0);
                else
                    s_ti <= to_unsigned(64, 7) - s_th(5 downto 0);
                end if;
            end if;
            if s_seq(5) = '1' then s_cm <= s_tq; end if;
            if s_seq(6) = '1' then s_sm <= s_tq; end if;
            -- step 7: Zoom and Swirl flow every way at once and turn all of the
            -- detail. In the fields that flow one way only the detail that
            -- can flow that way turns; the rest stays as it is in the picture.
            if s_seq(7) = '1' then
                if s_mode(2 downto 1) = "01" then
                    s_ah <= "1000";
                    s_av <= "1000";
                else
                    v_x := s_cm(5 downto 1) + 1;
                    s_ah <= v_x(4 downto 1);
                    v_x := s_sm(5 downto 1) + 1;
                    s_av <= v_x(4 downto 1);
                end if;
            end if;
            -- steps 8 .. 11: band gains x shares
            if s_seq(8) = '1' then s_mg <= s_g2; s_ms <= s_ah; end if;
            if s_seq(9) = '1' then s_g2d <= unsigned(v_gp(6 downto 3)); s_mg <= s_g3; end if;
            if s_seq(10) = '1' then s_g3d <= unsigned(v_gp(6 downto 3)); s_ms <= s_av; end if;
            if s_seq(11) = '1' then s_gvd <= unsigned(v_gp(6 downto 3)); end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Input side: latch, counters, Osc source, one-line luma buffer
    ---------------------------------------------------------------------------
    p_in : process(clk)
        variable v_ls  : std_logic;
        variable v_xp  : unsigned(11 downto 0);
        variable v_yi  : unsigned(11 downto 0);
        variable v_u1, v_u2 : unsigned(11 downto 0);
        variable v_t1, v_t4 : unsigned(7 downto 0);
        variable v_t2  : unsigned(5 downto 0);
        variable v_t3  : unsigned(3 downto 0);
        variable v_a   : unsigned(9 downto 0);
        variable v_dy  : signed(11 downto 0);
        variable v_m7  : unsigned(6 downto 0);
        variable v_m9  : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            -- c1: input latch (U/V swapped here and again at the output)
            s1_y    <= unsigned(data_in.y);
            s1_u    <= unsigned(data_in.v);
            s1_v    <= unsigned(data_in.u);
            s1_avid <= data_in.avid;
            s1_hs   <= data_in.hsync_n;
            s1_vs   <= data_in.vsync_n;
            s1_fn   <= data_in.field_n;

            if s1_avid = '1' then
                s_xa <= s_xa + 1;
            else
                s_xa <= (others => '0');
            end if;
            s_xa_d1 <= s_xa;
            s_xa_d2 <= s_xa_d1;

            -- vertical blanking = no active video for 1024 clocks
            s_fld <= '0';
            if s1_avid = '1' then
                s_nav <= (others => '0');
            elsif s_nav(10) = '0' then
                s_nav <= s_nav + 1;
                if s_nav = 1023 then
                    s_fld <= '1';
                end if;
            end if;

            -- line start: virtual coordinates (1080-line units), line count
            v_ls := data_in.avid and not s1_avid;
            if v_ls = '1' then
                s_vx <= (others => '0');
                if s_nav(10) = '1' then
                    s_ln <= "00";
                    s_vy <= (others => '0');
                else
                    if s_ln /= "11" then
                        s_ln <= s_ln + 1;
                    end if;
                    s_vy <= s_vy + resize(s_vstep_y, 19);
                end if;
            else
                s_vx <= s_vx + resize(s_vstep_x, 13);
            end if;

            -- per-line field terms as sign and size
            v_yi := resize(s_vy(18 downto 8), 12);
            v_dy := signed(v_yi) - to_signed(540, 12);
            s_ry_s <= v_dy(11);
            v_dy := v_dy xor (11 downto 0 => v_dy(11));
            if v_dy(10 downto 8) /= "000" then
                s_ry_m <= "11111";
            else
                s_ry_m <= unsigned(v_dy(7 downto 3));
            end if;
            -- Shear: a triangle down the screen, x 3/4, clipped
            if v_yi(8) = '1' then v_t1 := not v_yi(7 downto 0); else v_t1 := v_yi(7 downto 0); end if;
            s_sh_s <= not v_t1(7);
            if v_t1(7) = '1' then v_m7 := v_t1(6 downto 0); else v_m7 := not v_t1(6 downto 0); end if;
            v_m9 := resize(v_m7, 9) + resize(v_m7 & '0', 9);
            if v_m9(8 downto 7) /= "00" then
                s_sh_m <= "11111";
            else
                s_sh_m <= v_m9(6 downto 2);
            end if;

            -- Osc source: wide and medium diagonals, fine bars
            v_xp := s_vx(12 downto 1);
            v_u1 := v_xp + v_yi;
            v_u2 := v_xp - v_yi;
            if v_u1(8) = '1' then v_t1 := not v_u1(7 downto 0); else v_t1 := v_u1(7 downto 0); end if;
            if v_u2(6) = '1' then v_t2 := not v_u2(5 downto 0); else v_t2 := v_u2(5 downto 0); end if;
            if v_xp(4) = '1' then v_t3 := not v_xp(3 downto 0); else v_t3 := v_xp(3 downto 0); end if;
            if v_u2(9) = '1' then v_t4 := not v_u2(8 downto 1); else v_t4 := v_u2(8 downto 1); end if;
            s_osc_y <= to_unsigned(96, 10) + resize(v_t1 & '0', 10) + resize(v_t2 & '0', 10)
                       + resize(v_t2, 10) + resize(v_t3 & "00", 10);
            s_osc_u <= to_unsigned(256, 10) + resize(v_t1 & '0', 10);
            s_osc_v <= to_unsigned(256, 10) + resize(v_t4 & '0', 10);

            -- c2: source select
            if s_sw(4) = '1' then
                s2_y <= s_osc_y; s2_u <= s_osc_u; s2_v <= s_osc_v;
            else
                s2_y <= s1_y; s2_u <= s1_u; s2_v <= s1_v;
            end if;
            s2_avid <= s1_avid; s2_hs <= s1_hs; s2_vs <= s1_vs; s2_fn <= s1_fn;

            -- c3: line d (this line) beside line c (the line above, from the buffer)
            s3_y    <= s2_y;
            s3_avid <= s2_avid;
            s_c_y   <= unsigned(s_yl_q);
            s_hu0   <= unsigned(s_ul_q);

            -- c4: the bank's input (8 bit, held through blanking), half-width pairs
            s4_avid   <= s3_avid;
            s_p_first <= s3_avid and not s4_avid;
            s_hv <= '0';
            if s3_avid = '1' then
                s_p8 <= s_c_y(9 downto 2);
                if s_xa_d2(0) = '0' then
                    s_pc_e <= s_c_y(9 downto 2);
                    s_pd_e <= s3_y(9 downto 2);
                else
                    v_a := ('0' & s_pc_e & '1') + ('0' & s_c_y(9 downto 2) & '1');
                    s_hc <= v_a(9 downto 2);
                    v_a := ('0' & s_pd_e & '1') + ('0' & s3_y(9 downto 2) & '1');
                    s_hd <= v_a(9 downto 2);
                    s_hu <= s_hu0;
                    s_hi <= s_xa_d2(10 downto 1);
                    s_hv <= '1';
                end if;
            end if;
        end if;
    end process;

    p_yl : process(clk)
    begin
        if rising_edge(clk) then
            if s3_avid = '1' then
                r_yl(to_integer(s_xa_d2)) <= std_logic_vector(s3_y);
            end if;
            s_yl_q <= r_yl(to_integer(s_xa));
        end if;
    end process;

    p_ul : process(clk)
    begin
        if rising_edge(clk) then
            if s_hv = '1' then
                r_ul(to_integer(s_hi)) <= std_logic_vector(s_hc);
            end if;
            s_ul_q <= r_ul(to_integer(s_xa(10 downto 1)));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Vertical pair (half rate): c5 .. c7, then the alignment ring.
    -- D = (2c - u - d) / 4 leaves as 2 D x Angle; Q = (u - d) / 8 as 4 Q.
    ---------------------------------------------------------------------------
    p_vert : process(clk)
        variable v_s : unsigned(8 downto 0);
        variable v_e : signed(10 downto 0);
        variable v_m : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            -- c5
            v_s := resize(s_hu, 9) + resize(s_hd, 9);
            s_va_ns <= not v_s;
            s_va_o  <= signed('0' & s_hu) - signed('0' & s_hd);
            s_va_c  <= s_hc;
            -- c6 (no line above on the first two lines of a field)
            v_e := f_add1(signed(resize(s_va_c & '1', 11)), f_nx(s_va_ns, 11));
            if s_ln(1) = '1' then
                s_vb_d9 <= v_e(9 downto 1);
                s_vb_q  <= s_va_o(8 downto 1);
            else
                s_vb_d9 <= (others => '0');
                s_vb_q  <= (others => '0');
            end if;
            -- c7: the up/down share (x 0 .. 1 of 2 D)
            v_m := f_mul(s_vb_d9, s_av);
            s_dvg  <= f_sat(v_m(12 downto 3), 8);
            s_qvg  <= s_vb_q;
            -- each half-width sample sits here for two clocks: pixels 2j and
            -- 2j + 1 at c8. The ring runs every clock, so a line's last samples
            -- are flushed through blanking like everything else.
            s_rv_d  <= signed(s_rv_q(15 downto 8));
            s_rv_qq <= signed(s_rv_q(7 downto 0));
        end if;
    end process;

    p_rv : process(clk)
    begin
        if rising_edge(clk) then
            r_rv(to_integer(s_wp)) <= std_logic_vector(s_dvg) & std_logic_vector(s_qvg);
            s_rv_q <= r_rv(to_integer(s_wp - C_N_RV));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Decimators: L1 = box4 of the pixel stream, L2 = box4 of L1
    ---------------------------------------------------------------------------
    p_dec : process(clk)
        variable v_s : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            s_l1_v <= '0';
            v_s := s_d1_acc + resize(s_p8, 10);
            if s_p_first = '1' then
                s_d1_acc <= resize(s_p8, 10);
                s_d1_cnt <= "01";
                s_d1_pf  <= '1';
            else
                if s_d1_cnt = "11" then
                    s_l1     <= v_s(9 downto 2);
                    s_l1_v   <= '1';
                    s_l1_f   <= s_d1_pf;
                    s_d1_pf  <= '0';
                    s_d1_acc <= (others => '0');
                else
                    s_d1_acc <= v_s;
                end if;
                s_d1_cnt <= s_d1_cnt + 1;
            end if;

            s_l2_v <= '0';
            if s_l1_v = '1' then
                v_s := s_d2_acc + resize(s_l1, 10);
                if s_l1_f = '1' then
                    s_d2_acc <= resize(s_l1, 10);
                    s_d2_cnt <= "01";
                    s_d2_pf  <= '1';
                else
                    if s_d2_cnt = "11" then
                        s_l2     <= v_s(9 downto 2);
                        s_l2_v   <= '1';
                        s_l2_f   <= s_d2_pf;
                        s_d2_pf  <= '0';
                        s_d2_acc <= (others => '0');
                    else
                        s_d2_acc <= v_s;
                    end if;
                    s_d2_cnt <= s_d2_cnt + 1;
                end if;
            end if;
        end if;
    end process;

    s_bx(0)  <= s_p8;  s_bce(0) <= '1';     s_bfi(0) <= s_p_first;
    s_bx(1)  <= s_l1;  s_bce(1) <= s_l1_v;  s_bfi(1) <= s_l1_f;
    s_bx(2)  <= s_l2;  s_bce(2) <= s_l2_v;  s_bfi(2) <= s_l2_f;

    ---------------------------------------------------------------------------
    -- Quadrature pairs, one per band, on the window x-3 .. x+3:
    --   2 D  = (2 x0 + 1 - (x-2 + x+2)) / 2
    --   2 Q  = (14 d1 + 3 e3 + 8) / 16, d1 = x-1 - x+1, e3 = x+3 - x-3
    --        = (4 (4 d1 + 2 + e3) - (2 d1 + e3)) / 16
    -- On a band's first sample of a line every tap loads that sample (the left
    -- edge is replicated); the output computed on that strobe (s_bfo) is the
    -- only one that still saw the line before, and the interpolators drop it.
    -- The right edge is the held last pixel running on through blanking.
    ---------------------------------------------------------------------------
    g_pair : for b in 0 to 2 generate
        signal t1, t3, t4, t5 : unsigned(7 downto 0) := (others => '0');
        signal nt2, nt6 : unsigned(7 downto 0) := (others => '0');
        signal a_ns : unsigned(8 downto 0) := (others => '0');
        signal a_d1, a_e3 : signed(8 downto 0) := (others => '0');
        signal a_v, a_f, b_v, b_f : std_logic := '0';
        signal b_d9 : signed(8 downto 0) := (others => '0');
        signal b_r  : signed(11 downto 0) := (others => '0');
        signal b_nq : signed(10 downto 0) := (others => '0');
    begin
        s_d9(b)  <= b_d9;
        s_nt5(b) <= not t5;

        process(clk)
            variable v_s : unsigned(8 downto 0);
            variable v_e : signed(10 downto 0);
            variable v_q : signed(10 downto 0);
            variable v_o : signed(13 downto 0);
            variable v_r : signed(11 downto 0);
        begin
            if rising_edge(clk) then
                if s_bce(b) = '1' then
                    if s_bfi(b) = '1' then
                        t1 <= s_bx(b); nt2 <= not s_bx(b); t3 <= s_bx(b);
                        t4 <= s_bx(b); t5 <= s_bx(b); nt6 <= not s_bx(b);
                    else
                        t1 <= s_bx(b); nt2 <= not t1; t3 <= not nt2;
                        t4 <= t3; t5 <= t4; nt6 <= not t5;
                    end if;
                    -- stage a: the centre is t3 in this cycle
                    v_s := resize(t1, 9) + resize(t5, 9);
                    a_ns <= not v_s;
                    a_d1 <= f_add1(signed(resize(t4, 9)), f_nx(nt2, 9));
                    a_e3 <= f_add1(signed(resize(s_bx(b), 9)), f_nx(nt6, 9));
                    a_f  <= s_bfi(b);
                end if;
                a_v <= s_bce(b);
                -- stage b: the centre has moved on to t4
                if a_v = '1' then
                    v_e := f_add1(signed(resize(t4 & '1', 11)), f_nx(a_ns, 11));
                    b_d9 <= v_e(9 downto 1);
                    v_r  := shift_left(resize(a_d1, 12), 2);
                    v_r(1) := '1';
                    b_r  <= v_r + resize(a_e3, 12);
                    v_q  := shift_left(resize(a_d1, 11), 1) + resize(a_e3, 11);
                    b_nq <= not v_q;
                    b_f  <= a_f;
                end if;
                b_v <= a_v;
                -- stage c
                if b_v = '1' then
                    v_o := f_add1(shift_left(resize(b_r, 14), 2), resize(b_nq, 14));
                    s_q10(b) <= v_o(13 downto 4);
                    s_bfo(b) <= b_f;
                end if;
                s_bvo(b) <= b_v;
            end if;
        end process;

        -- band 1 leaves at pixel rate with its x 2 gain, clipped to 8 bits.
        -- (Its own process: assigned inside the one above, bands 2 and 3
        -- would each hold an idle driver on these registers in simulation.)
        g_b1 : if b = 0 generate
            process(clk)
                variable v_o : signed(13 downto 0);
                variable v_m : signed(12 downto 0);
            begin
                if rising_edge(clk) then
                    v_o := f_add1(shift_left(resize(b_r, 14), 2), resize(b_nq, 14));
                    v_m := f_mul(b_d9, s_ah);
                    s_bdm <= v_m(12 downto 3);
                    s_bqm <= f_sat(v_o(13 downto 4), 8);
                    s_bd0 <= f_sat(s_bdm, 8);
                    s_bq0 <= s_bqm;
                end if;
            end process;
        end generate;
    end generate;

    ---------------------------------------------------------------------------
    -- Alignment rings
    ---------------------------------------------------------------------------
    p_rings : process(clk)
    begin
        if rising_edge(clk) then
            s_wp <= s_wp + 1;
            -- band 1: c10 -> c90
            s_b1_d  <= signed(s_b1_q(15 downto 8));
            s_b1_qq <= signed(s_b1_q(7 downto 0));
            -- main luma: c3 -> c94, about mid grey
            s_ymc <= signed('0' & s_ym_q(9 downto 0)) - to_signed(502, 11);
            -- body: c96 -> c103, back on its pedestal
            s_bodyp <= resize(signed(s_bd_q(12 downto 0)), 14) + signed(resize(s_ped, 14));
        end if;
    end process;

    p_rb1 : process(clk)
    begin
        if rising_edge(clk) then
            r_b1(to_integer(s_wp)) <= std_logic_vector(s_bd0) & std_logic_vector(s_bq0);
            s_b1_q <= r_b1(to_integer(s_wp - C_N_B1));
        end if;
    end process;

    p_rb2 : process(clk)
    begin
        if rising_edge(clk) then
            if s_bvo(1) = '1' then
                r_b2(to_integer(s_w2)) <= "0000" & std_logic_vector(s_nt5(1)) & s_bfo(1)
                                          & std_logic_vector(s_q10(1)) & std_logic_vector(s_d9(1));
            end if;
            s_b2_q <= r_b2(to_integer(s_w2 - C_R_B2));
        end if;
    end process;

    p_rym : process(clk)
    begin
        if rising_edge(clk) then
            r_ym(to_integer(s_wp)) <= "000000" & std_logic_vector(s_c_y);
            s_ym_q <= r_ym(to_integer(s_wp - C_N_Y));
        end if;
    end process;

    p_rua : process(clk)
    begin
        if rising_edge(clk) then
            r_ua(to_integer(s_wp)) <= '0' & (not (s_ln(1) or s_ln(0))) & s2_avid & s2_fn & s2_vs & s2_hs
                                      & std_logic_vector(s2_u);
            s_ua_q <= r_ua(to_integer(s_wp - C_N_UV));
        end if;
    end process;

    p_rva : process(clk)
    begin
        if rising_edge(clk) then
            r_va(to_integer(s_wp)) <= "000000" & std_logic_vector(s2_v);
            s_va_q <= r_va(to_integer(s_wp - C_N_UV));
        end if;
    end process;

    p_rbd : process(clk)
    begin
        if rising_edge(clk) then
            r_bd(to_integer(s_wp)) <= "000" & std_logic_vector(s_body_m);
            s_bd_q <= r_bd(to_integer(s_wp - C_N_BD));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Band gains, then linear interpolators back to pixel rate. Each holds
    -- the last sample (as its inverse), the step to the new one and a running
    -- sum that takes four steps to arrive, so it lands on every sample exactly
    -- and needs no reload. A line's first strobe clears it.
    ---------------------------------------------------------------------------
    p_b23 : process(clk)
        variable v_p13 : signed(12 downto 0);
        variable v_p14 : signed(13 downto 0);
        variable v_tick : std_logic;
        variable v_clr  : std_logic;
        variable v_b    : signed(9 downto 0);
    begin
        if rising_edge(clk) then
            -- band 2: ring in ticks, fabric register, gain
            if s_bvo(1) = '1' then
                s_w2 <= s_w2 + 1;
            end if;
            s_b2_vs <= s_bvo(1) & s_b2_vs(1 to 5);
            if s_b2_vs(2) = '1' then
                s_b2_o <= s_b2_q(19 downto 0);
            end if;
            -- (the ring carries the field's luma one sample early)
            if s_b2_vs(4) = '1' then
                s_b2_u <= signed('0' & s_b2_q(27 downto 20)) - to_signed(148, 9);
            end if;
            s_g2_v <= s_b2_vs(6);
            if s_b2_vs(6) = '1' then
                v_p13 := f_mul(signed(s_b2_o(8 downto 0)), s_g2d);
                s_g2x(0) <= v_p13(12 downto 4);
                v_p14 := f_mul(signed(s_b2_o(18 downto 9)), s_g2);
                s_g2x(1) <= v_p14(12 downto 4);
                s_g2_f <= s_b2_o(19);
            end if;
            v_clr := s_g2_v and s_g2_f;
            for l in 0 to 1 loop
                if s_g2_v = '1' then
                    if s_g2_f = '1' then
                        s_i2_dl(l) <= (others => '0');
                        s_i2_np(l) <= (others => '1');
                    else
                        s_i2_dl(l) <= f_add1(resize(s_g2x(l), 10), resize(s_i2_np(l), 10));
                        s_i2_np(l) <= not s_g2x(l);
                    end if;
                end if;
                if v_clr = '1' then
                    s_i2_ac(l) <= (others => '0');
                else
                    s_i2_ac(l) <= s_i2_ac(l) + resize(s_i2_dl(l), 11);
                end if;
            end loop;

            -- band 3: gain straight after the pair
            s_b3_vs <= s_bvo(2) & s_b3_vs(1 to 2);
            s_g3_v <= s_b3_vs(3);
            if s_b3_vs(3) = '1' then
                v_p13 := f_mul(s_d9(2), s_g3d);
                s_g3x(0) <= v_p13(12 downto 4);
                v_p14 := f_mul(s_q10(2), s_g3);
                s_g3x(1) <= v_p14(12 downto 4);
                s_g3_f <= s_bfo(2);
            end if;
            -- to 1/4 rate: a step every 4 clocks
            v_clr := s_g3_v and s_g3_f;
            if s_g3_v = '1' then
                s_m3_sub <= "01";
            else
                s_m3_sub <= s_m3_sub + 1;
            end if;
            if s_g3_v = '1' or s_m3_sub = "00" then
                v_tick := '1';
            else
                v_tick := '0';
            end if;
            s_m3_t1 <= v_tick;
            for l in 0 to 1 loop
                if s_g3_v = '1' then
                    if s_g3_f = '1' then
                        s_m3_dl(l) <= (others => '0');
                        s_m3_np(l) <= (others => '1');
                    else
                        s_m3_dl(l) <= f_add1(resize(s_g3x(l), 10), resize(s_m3_np(l), 10));
                        s_m3_np(l) <= not s_g3x(l);
                    end if;
                end if;
                if v_clr = '1' then
                    s_m3_ac(l) <= (others => '0');
                elsif v_tick = '1' then
                    s_m3_ac(l) <= s_m3_ac(l) + resize(s_m3_dl(l), 11);
                end if;
                -- to pixel rate
                v_b := s_m3_ac(l)(10 downto 1);
                if v_clr = '1' then
                    s_p3_dl(l) <= (others => '0');
                    s_p3_np(l) <= (others => '1');
                elsif s_m3_t1 = '1' then
                    s_p3_dl(l) <= f_add1(resize(v_b, 11), resize(s_p3_np(l), 11));
                    s_p3_np(l) <= not v_b;
                end if;
                if v_clr = '1' then
                    s_p3_ac(l) <= (others => '0');
                else
                    s_p3_ac(l) <= s_p3_ac(l) + resize(s_p3_dl(l), 12);
                end if;
            end loop;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Coarse up/down band, writing. The 16-pixel boxes of band 3 (two of them
    -- to a column at HD, one at SD) go through a one-pole filter down each
    -- column. On the line where a row ends its value is stored. The new
    -- picture sits five slots below the one on show, so a row lands where a
    -- row was that the display has left (rows r-3 .. r+4 are in use), and the
    -- rows of a pair always belong to one field.
    ---------------------------------------------------------------------------
    p_cw : process(clk)
        variable v_ls : std_logic;
        variable v_n  : unsigned(21 downto 0);
        variable v_wi : unsigned(6 downto 0);
        variable v_t  : std_logic;
        variable v_d  : signed(12 downto 0);
        variable v_s  : signed(12 downto 0);
        variable v_r  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            v_ls := data_in.avid and not s1_avid;
            if v_ls = '1' then
                if s_nav(10) = '1' then
                    s_cvv  <= (others => '0');
                    s_c1st <= '1';
                    s_ccap <= '0';
                    s_cbr  <= s_cbw;
                    s_cbw  <= s_cbw - 5;
                    s_crm  <= s_crl;
                else
                    v_n    := s_cvv + resize(s_cdv, 22);
                    s_cvv  <= v_n;
                    s_c1st <= '0';
                    s_ccap <= v_n(16) xor s_cvv(16);
                    if v_n(16) /= s_cvv(16) then
                        s_crl <= s_cvv(21 downto 16);
                    end if;
                end if;
            end if;
            s_csl <= s_cbw + s_crl;
            s_cwa <= s_csl & s_cwc;

            -- the column's average, 9 bits
            v_t := '0';
            if s_l2_v = '1' then
                if s_l2_f = '1' then
                    v_wi := (others => '0');
                elsif s_cwi = 127 then
                    v_wi := s_cwi;
                else
                    v_wi := s_cwi + 1;
                end if;
                s_cwi <= v_wi;
                s_cl2 <= s_l2;
                if s_is_sd = '1' then
                    s_cwx <= s_l2 & '0';
                    s_cwc <= v_wi(5 downto 0);
                    v_t   := '1';
                else
                    s_cwx <= resize(s_l2, 9) + resize(s_cl2, 9);
                    s_cwc <= v_wi(6 downto 1);
                    v_t   := v_wi(0);
                end if;
            end if;
            s_ct <= v_t & s_ct(1 to 5);

            -- the filter: read, difference, step, write
            s_cfo <= unsigned(s_cf_q(11 downto 0));
            s_cfd <= signed(resize(s_cwx & "000", 13)) - signed(resize(s_cfo, 13));
            case s_ck is
                when "01"   => v_d := shift_right(s_cfd, 1);
                when "10"   => v_d := shift_right(s_cfd, 2);
                when others => v_d := shift_right(s_cfd, 3);
            end case;
            v_s := signed(resize(s_cfo, 13)) + v_d;
            if s_ct(4) = '1' then
                if s_c1st = '1' then
                    s_cfn <= s_cwx & "000";
                else
                    s_cfn <= unsigned(v_s(11 downto 0));
                end if;
            end if;
            v_r     := s_cfn + 8;
            s_csd   <= std_logic_vector(v_r(11 downto 4));
            s_cs_we <= s_ct(5) and s_ccap;
        end if;
    end process;

    p_rcf : process(clk)
    begin
        if rising_edge(clk) then
            if s_ct(5) = '1' then
                r_cf(to_integer(s_cwc)) <= "0000" & std_logic_vector(s_cfn);
            end if;
            s_cf_q <= r_cf(to_integer(s_cwc));
        end if;
    end process;

    p_rcs : process(clk)
    begin
        if rising_edge(clk) then
            if s_cs_we = '1' then
                r_cs(to_integer(s_cwa)) <= s_csd;
            end if;
            s_cs_q <= r_cs(to_integer(s_vra));
        end if;
    end process;

    p_rcw : process(clk)
    begin
        if rising_edge(clk) then
            s_vwq <= C_CW(to_integer(s_vwa));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Coarse up/down band, reading: for every column the eight rows around
    -- the line twice (2 D, then 2 Q), each a weighted sum of the rows, x its
    -- gain; then the same kind of interpolator across as the other bands,
    -- landing on a column's value in the column's middle. The first column is
    -- computed twice, so its value stands from the left edge on.
    ---------------------------------------------------------------------------
    p_cr : process(clk)
        variable v_e  : signed(10 downto 0);
        variable v_go : std_logic;
        variable v_j  : signed(7 downto 0);
        variable v_ln : unsigned(5 downto 0);
        variable v_g  : unsigned(3 downto 0);
        variable v_p  : signed(13 downto 0);
        variable v_a  : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            -- this line's place among the rows (a stored row's centre is
            -- 11/16 below its top edge, the filter's delay taken off)
            v_e   := signed('0' & s_cvv(21 downto 12)) - 11;
            s_cr  <= v_e(10 downto 4);
            s_cfr <= unsigned(v_e(3 downto 0));

            v_go := '0';
            if (s_is_sd = '1' and s_lsc = 52) or (s_is_sd = '0' and s_lsc = 76) then
                v_go := '1';
            end if;

            -- items: 16 to a column, a column every 32 clocks (SD 16)
            s_vsl <= s_vsl + 1;
            if s_is_sd = '1' then
                s_vsl(4) <= '0';
            end if;
            s_iv <= (s_von and not s_vsl(4)) & s_iv(1 to 8);
            s_it(1) <= s_vsl(3 downto 0);
            s_it(2) <= s_it(1);
            s_it(3) <= s_it(2);
            -- row of the item, inside the rows stored, then its slot
            v_j   := signed(resize(s_vsl(2 downto 0), 8));
            v_j   := v_j - 3;
            s_vrn <= resize(s_cr, 8) + v_j;
            if s_vrn < 0 then
                s_vrc <= (others => '0');
            elsif s_vrn > signed('0' & s_crm) then
                s_vrc <= s_crm;
            else
                s_vrc <= unsigned(s_vrn(5 downto 0));
            end if;
            v_ln  := s_cbr + s_vrc;
            s_vra <= v_ln & s_vcol;
            s_vwa <= s_it(2) & s_cfr;
            if s_iv(2) = '1' and s_it(2) = "1111" then
                s_vfst <= '0';
                if s_vfst = '0' and s_vcol /= 63 then
                    s_vcol <= s_vcol + 1;
                end if;
            end if;
            -- (s_vra, s_vwa hold item 3; the stores' registers 4; fabric 5)
            if s_it(3)(2 downto 0) = "000" then s_i0(4) <= '1'; else s_i0(4) <= '0'; end if;
            if s_it(3)(2 downto 0) = "111" then s_i7(4) <= '1'; else s_i7(4) <= '0'; end if;
            s_il(4) <= s_it(3)(3);
            for i in 5 to 9 loop
                s_i0(i) <= s_i0(i - 1);
                s_i7(i) <= s_i7(i - 1);
                s_il(i) <= s_il(i - 1);
            end loop;
            s_vx8 <= unsigned(s_cs_q);
            s_vw  <= s_vwq;
            -- 6, 7: the product in two halves
            s_vml <= f_mul(signed(s_vw(8 downto 0)), s_vx8(3 downto 0));
            s_vmh <= f_mul(signed(s_vw(8 downto 0)), s_vx8(7 downto 4));
            s_vmp <= resize(s_vml, 17) + shift_left(resize(s_vmh, 17), 4);
            -- 8: the sum
            if s_i0(7) = '1' then
                s_vac <= s_vmp;
            else
                s_vac <= s_vac + s_vmp;
            end if;
            -- 9: gain
            if s_il(8) = '1' then v_g := s_g3; else v_g := s_gvd; end if;
            v_p := f_mul(s_vac(16 downto 7), v_g);
            if s_iv(8) = '1' and s_i7(8) = '1' then
                if s_il(8) = '1' then
                    s_vl(1) <= v_p(12 downto 4);
                else
                    s_vl(0) <= v_p(12 downto 4);
                end if;
            end if;
            -- across: 32 (SD 16) steps from one column's value to the next
            for l in 0 to 1 loop
                if s_iv(9) = '1' and s_i7(9) = '1' and s_il(9) = '1' then
                    s_vdl(l) <= f_add1(resize(s_vl(l), 10), resize(s_vnp(l), 10));
                    s_vnp(l) <= not s_vl(l);
                end if;
                v_a := resize(s_vdl(l), 14);
                if s_is_sd = '1' then
                    v_a := shift_left(resize(s_vdl(l), 14), 1);
                end if;
                s_vi(l) <= s_vi(l) + v_a;
            end loop;

            if v_go = '1' then
                s_von  <= '1';
                s_vfst <= '1';
                s_vsl  <= (others => '0');
                s_vcol <= (others => '0');
                s_iv   <= (others => '0');
                for l in 0 to 1 loop
                    s_vdl(l) <= (others => '0');
                    s_vnp(l) <= (others => '1');
                    s_vi(l)  <= (others => '0');
                end loop;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Direction field and per-pixel phase. The geometric fields come from the
    -- input-side counters 86 pixels ahead (in s_ncx); the Luma field is the
    -- 4-pixel luma that rides in the band-2 ring.
    ---------------------------------------------------------------------------
    p_field : process(clk)
        variable v_x  : signed(13 downto 0);
        variable v_xm : unsigned(4 downto 0);
        variable v_u  : signed(8 downto 0);
        variable v_lm : unsigned(4 downto 0);
        variable v_ls : std_logic;
        variable v_hs : std_logic;
        variable v_hm : unsigned(4 downto 0);
        variable v_ab : signed(11 downto 0);
        variable v_pb : unsigned(7 downto 0);
        variable v_sg : std_logic_vector(4 downto 0);
    begin
        if rising_edge(clk) then
            s_rxr <= signed('0' & s_vx) + s_ncx;

            v_x := s_rxr xor (13 downto 0 => s_rxr(13));
            if v_x(12 downto 9) /= "0000" then
                v_xm := "11111";
            else
                v_xm := unsigned(v_x(8 downto 4));
            end if;
            -- s_b2_u = not(luma / 4) - 148, so luma / 4 - 108 = not s_b2_u
            v_ls := not s_b2_u(8);
            v_u  := s_b2_u xor (8 downto 0 => s_b2_u(8));
            if v_u(7 downto 6) /= "00" then
                v_lm := "11111";
            else
                v_lm := unsigned(v_u(5 downto 1));
            end if;

            -- the field at Angle 0: sideways part ...
            case to_integer(s_mode) is
                when 0 =>                       -- Pan
                    v_hs := '0';        v_hm := "11111";
                when 1 | 2 | 3 =>               -- Part, Zoom, Swirl
                    v_hs := s_rxr(13);  v_hm := v_xm;
                when 4 =>                       -- Shear
                    v_hs := s_sh_s;     v_hm := s_sh_m;
                when others =>                  -- Luma
                    v_hs := v_ls;       v_hm := v_lm;
            end case;
            s_f1_a <= f_cneg(signed('0' & v_hm), v_hs);
            -- ... and up/down part (steady along a line)
            if s_mode(2 downto 1) = "01" then
                s_f1_b <= f_cneg(signed('0' & s_ry_m), s_ry_s);
            else
                s_f1_b <= (others => '0');
            end if;
            -- turned by Angle: h = a cos - b sin, v = a sin + b cos. The signs
            -- of cos and sin wait: (cos, sin) = c (|cos|, k |sin|), so k goes
            -- into the sums and c (or the sine's own sign) into the result
            s_f2_ac <= f_mul(s_f1_a, s_cm);
            s_f2_as <= f_mul(s_f1_a, s_sm);
            s_f2_bc <= f_mul(s_f1_b, s_cm);
            s_f2_bs <= f_mul(s_f1_b, s_sm);
            s_f3_h  <= f_addsub(s_f2_ac, s_f2_bs, not s_th(6));
            s_f3_v  <= f_addsub(s_f2_as, s_f2_bc, s_th(6));
            -- sign and size; these hold pixel k at c92 (Cross: sideways reversed)
            s_fh_s <= s_f3_h(11) xor s_th(7) xor s_th(6) xor s_sw(3);
            v_ab   := f_cneg(s_f3_h, s_f3_h(11));
            if v_ab(10) = '1' then
                s_fh_m <= "11111";
            else
                s_fh_m <= unsigned(v_ab(9 downto 5));
            end if;
            s_fv_s <= s_f3_v(11) xor s_th(7);
            v_ab   := f_cneg(s_f3_v, s_f3_v(11));
            if v_ab(10) = '1' then
                s_fv_m <= "11111";
            else
                s_fv_m <= unsigned(v_ab(9 downto 5));
            end if;

            -- phase accumulator, cleared so that it holds pixel k at c93
            if s_p_first = '1' then
                s_lsc <= to_unsigned(C_LS, 7);
            elsif s_lsc /= 0 then
                s_lsc <= s_lsc - 1;
            end if;
            if s_lsc = 1 then
                s_ph <= (others => '0');
            else
                s_ph <= s_ph + resize(s_ph_step, 20);
            end if;
            -- c94: quadrant and CORDIC directions; a negative field turns the
            -- phase the other way (exactly: the quadrant mirrors, the residual
            -- rotation reverses)
            v_pb := s_ph(19 downto 12) + s_ph0;
            s_quad(0) <= v_pb(6);
            s_quad(1) <= v_pb(7) xor (v_pb(6) and s_sgn1);
            v_sg := C_SIG(to_integer(v_pb(5 downto 0)));
            if s_sgn1 = '1' then
                v_sg := not v_sg;
            end if;
            s_sg1 <= v_sg;
            s_sg2 <= s_sg1;
            s_sg3 <= s_sg2;
            s_sg4 <= s_sg3;
            s_sg5 <= s_sg4;
            s_sg6 <= s_sg5;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Mixer: c91 .. c105
    ---------------------------------------------------------------------------
    p_mix : process(clk)
        variable v_q  : signed(12 downto 0);
        variable v_d  : signed(11 downto 0);
        variable v_x, v_y : signed(11 downto 0);
        variable v_bm : signed(17 downto 0);
        variable v_n1 : signed(11 downto 0);
        variable v_u  : unsigned(10 downto 0);
        variable v_w  : unsigned(11 downto 0);
        variable v_h  : signed(12 downto 0);
        variable v_c  : signed(13 downto 0);
        variable v_o  : unsigned(9 downto 0);
        variable v_ok : std_logic;
        variable v_n4 : signed(12 downto 0);
        variable v_d11 : signed(10 downto 0);
    begin
        if rising_edge(clk) then
            -- c91: bands 1 + 2
            s_m1_d <= resize(s_b1_d, 10) + resize(s_i2_ac(0)(10 downto 2), 10);
            s_m1_q <= resize(s_b1_qq, 10) + resize(s_i2_ac(1)(10 downto 2), 10);
            -- c92: + band 3 (Counter: the coarse band flows the other way)
            s_m2_d <= resize(s_m1_d, 11) + resize(s_p3_ac(0)(11 downto 3), 11);
            s_m2_q <= f_addsub(resize(s_m1_q, 11), resize(s_p3_ac(1)(11 downto 3), 11), s_sw(1));
            -- c92: the two up/down bands together (Counter: the coarse one reversed)
            s_vd <= resize(s_rv_d, 10) + resize(s_vi(0)(13 downto 5), 10);
            s_vq <= f_addsub(resize(s_rv_qq, 11), resize(s_vi(1)(13 downto 4), 11), s_sw(1));
            -- c93: steer the quadrature parts by the size of the field
            s_mh   <= f_mul(s_m2_q, s_fh_m);
            s_mv   <= f_mul(s_vq, s_fv_m);
            s_m3_d <= s_m2_d + resize(s_vd, 11);
            s_qsub <= s_fh_s xor s_fv_s;
            s_sgn1 <= s_fh_s;
            -- c94: Q in half units, D stored inverted
            v_q := f_addsub(resize(s_mh(15 downto 4), 13), resize(s_mv(15 downto 5), 13), s_qsub);
            s_m4_q  <= f_sat(v_q, 11);
            s_m4_nd <= not f_sat(s_m3_d, 10);
            -- c95: quadrant turn; the body = picture - detail - mid grey
            v_d11 := shift_left(resize(not s_m4_nd, 11), 1);
            v_d := resize(v_d11, 12);
            if s_quad(0) = '0' then
                v_x := v_d;
                v_y := resize(s_m4_q, 12);
            else
                v_x := resize(s_m4_q, 12);
                v_y := v_d;
            end if;
            s_cx0 <= f_cneg(v_x, s_quad(1));
            s_cy0 <= f_cneg(v_y, s_quad(1) xor s_quad(0));
            v_n4 := shift_left(resize(s_m4_nd, 13), 2);
            v_n4(1 downto 0) := "11";
            s_body_in <= f_add1(resize(s_ymc, 13), v_n4);
            -- c96 .. c100: CORDIC, one step a stage
            s_cx1 <= f_addsub(s_cx0, shift_right(s_cy0, 1), not s_sg2(0));
            s_cy1 <= f_addsub(s_cy0, shift_right(s_cx0, 1), s_sg2(0));
            s_cx2 <= f_addsub(s_cx1, shift_right(s_cy1, 2), not s_sg3(1));
            s_cy2 <= f_addsub(s_cy1, shift_right(s_cx1, 2), s_sg3(1));
            s_cx3 <= f_addsub(s_cx2, shift_right(s_cy2, 3), not s_sg4(2));
            s_cy3 <= f_addsub(s_cy2, shift_right(s_cx2, 3), s_sg4(2));
            s_cx4 <= f_addsub(s_cx3, shift_right(s_cy3, 4), not s_sg5(3));
            s_cy4 <= f_addsub(s_cy3, shift_right(s_cx3, 4), s_sg5(3));
            s_cx5 <= f_addsub(s_cx4, shift_right(s_cy4, 5), not s_sg6(4));
            s_cy5 <= f_addsub(s_cy4, shift_right(s_cx4, 5), s_sg6(4));
            -- c96: body level (K6), into its ring
            v_bm := f_mul(s_body_in, s_vid);
            s_body_m <= v_bm(16 downto 4);
            -- c101: Neon folds the rotated detail to one polarity, x 1.25
            if s_sw(2) = '1' and s_cx5(11) = '1' then
                v_n1 := not (s_cx5 - 1);
            else
                v_n1 := s_cx5;
            end if;
            if s_sw(2) = '1' then
                v_u := unsigned(v_n1(10 downto 0));
                v_w := resize(v_u, 12) + resize(v_u(10 downto 2), 12);
                s_pn <= signed('0' & v_w);
            else
                s_pn <= resize(v_n1, 13);
            end if;
            s_rn <= s_cy5;
            -- c102: drive in two halves; the two colour axes
            s_pd_lo <= f_mul(s_pn, s_gd(2 downto 0));
            s_pd_hi <= f_mul(s_pn, s_gd(5 downto 3));
            v_h := resize(shift_right(s_pn, 1), 13);
            s_e1 <= resize(s_rn, 13) - v_h;
            s_h1 <= resize(s_rn, 13) + v_h;
            -- c103: drive x detail / 8; fringe gain; chroma body
            s_pd3 <= resize(s_pd_hi, 17) + resize(shift_right(s_pd_lo, 3), 17);
            s_ek  <= f_mul(s_e1, s_mk);
            s_nhk <= not f_mul(s_h1, s_mk);
            v_c := f_mul(signed((not s_uo_r(9)) & s_uo_r(8 downto 0)), s_vidc);
            s_ub <= v_c(12 downto 3);
            v_c := f_mul(signed((not s_vo_r(9)) & s_vo_r(8 downto 0)), s_vidc);
            s_vb <= v_c(12 downto 3);
            -- c104
            s_ys <= resize(s_bodyp, 16) + resize(s_pd3, 16);
            s_us <= resize(s_ub, 16) + resize(s_ek(17 downto 3), 16);
            s_vs <= f_add1(resize(s_vb, 16), resize(s_nhk(17 downto 3), 16));
            -- c105: clamp by the top bits; neutral outside the active line and
            -- on a field's first line (it has no line above it)
            if s_sy(104)(3) = '1' and s_sy(104)(4) = '0' then
                v_ok := '1';
            else
                v_ok := '0';
            end if;
            if v_ok = '0' or s_ys(15) = '1' then
                v_o := (others => '0');
            elsif s_ys(14 downto 10) /= "00000" or s_ys(9 downto 8) = "11" then
                v_o := to_unsigned(767, 10);
            else
                v_o := unsigned(s_ys(9 downto 0));
            end if;
            -- (held after the last pixel: the filter's right neighbour there)
            if s_sy(104)(3) = '1' then
                s_yo2 <= v_o + 64;
            end if;
            if v_ok = '0' then
                s_uo <= to_unsigned(512, 10);
            elsif s_us(15) = '0' and (s_us(14 downto 9) /= "000000" or s_us(8 downto 6) = "111") then
                s_uo <= to_unsigned(959, 10);
            elsif s_us(15) = '1' and (s_us(14 downto 9) /= "111111" or s_us(8 downto 6) = "000") then
                s_uo <= to_unsigned(64, 10);
            else
                s_uo <= unsigned((not s_us(9)) & s_us(8 downto 0));
            end if;
            if v_ok = '0' then
                s_vo <= to_unsigned(512, 10);
            elsif s_vs(15) = '0' and (s_vs(14 downto 9) /= "000000" or s_vs(8 downto 6) = "111") then
                s_vo <= to_unsigned(959, 10);
            elsif s_vs(15) = '1' and (s_vs(14 downto 9) /= "111111" or s_vs(8 downto 6) = "000") then
                s_vo <= to_unsigned(64, 10);
            else
                s_vo <= unsigned((not s_vs(9)) & s_vs(8 downto 0));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Output conditioning and blanking gate (c106 .. c112), the same in every
    -- mode. The detail this program drives is sharp, near full swing and in
    -- motion, and its colour fringes swing at pixel rate: the picture that
    -- gives thick bars on HD HDMI. So luma goes through [1 2 1] / 4 and
    -- chroma through [1 2 2 2 2 2 2 2 1] / 16 (the output is 4:2:2 anyway).
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_s : unsigned(11 downto 0);
        variable v_a, v_b : unsigned(10 downto 0);
        variable v_c, v_d : unsigned(12 downto 0);
        variable v_f : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            -- chroma + syncs leave their ring at c102
            s_uo_r <= unsigned(s_ua_q(9 downto 0));
            s_vo_r <= unsigned(s_va_q(9 downto 0));
            s_sy(102) <= s_ua_q(14 downto 10);
            for i in 103 to 111 loop
                s_sy(i) <= s_sy(i - 1);
            end loop;

            -- luma: window, filtered centre (c107), then beside the chroma (c111)
            s_w1y <= s_yo2;
            if s_sy(105)(3) = '1' and s_sy(106)(3) = '0' then
                s_w2y <= s_yo2;         -- the first pixel is its own left neighbour
            else
                s_w2y <= s_w1y;
            end if;
            v_s := resize(s_yo2, 12) + resize(s_w1y & '0', 12) + resize(s_w2y, 12) + 2;
            s_fy <= v_s(11 downto 2);
            s_fyd(1) <= s_fy;
            for i in 2 to 4 loop
                s_fyd(i) <= s_fyd(i - 1);
            end loop;

            -- chroma: sums of four samples (c106), then four of those, two
            -- pairs four samples apart (c111)
            s_cxu(1) <= s_uo;
            s_cxv(1) <= s_vo;
            for i in 2 to 3 loop
                s_cxu(i) <= s_cxu(i - 1);
                s_cxv(i) <= s_cxv(i - 1);
            end loop;
            v_a := resize(s_uo, 11) + resize(s_cxu(1), 11);
            v_b := resize(s_cxu(2), 11) + resize(s_cxu(3), 11);
            s_cqu(0) <= resize(v_a, 12) + resize(v_b, 12);
            v_a := resize(s_vo, 11) + resize(s_cxv(1), 11);
            v_b := resize(s_cxv(2), 11) + resize(s_cxv(3), 11);
            s_cqv(0) <= resize(v_a, 12) + resize(v_b, 12);
            for i in 1 to 5 loop
                s_cqu(i) <= s_cqu(i - 1);
                s_cqv(i) <= s_cqv(i - 1);
            end loop;
            v_c := resize(s_cqu(0), 13) + resize(s_cqu(1), 13);
            v_d := resize(s_cqu(4), 13) + resize(s_cqu(5), 13);
            v_f := resize(v_c, 14) + resize(v_d, 14) + 8;
            s_fu2 <= v_f(13 downto 4);
            v_c := resize(s_cqv(0), 13) + resize(s_cqv(1), 13);
            v_d := resize(s_cqv(4), 13) + resize(s_cqv(5), 13);
            v_f := resize(v_c, 14) + resize(v_d, 14) + 8;
            s_fv2 <= v_f(13 downto 4);

            -- c112: gate
            if s_sy(111)(3) = '1' and s_sy(111)(4) = '0' then
                s_out.y <= std_logic_vector(s_fyd(4));
                s_out.u <= std_logic_vector(s_fv2);
                s_out.v <= std_logic_vector(s_fu2);
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= s_sy(111)(3);
            s_out.field_n <= s_sy(111)(2);
            s_out.vsync_n <= s_sy(111)(1);
            s_out.hsync_n <= s_sy(111)(0);
        end if;
    end process;

    data_out <= s_out;

end architecture phasor;
