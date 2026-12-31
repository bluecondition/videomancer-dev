-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- This file is part of Videomancer Community Programs.
-- See LICENSE file in the repository root for full license text.
--
-- Trapquant: catalogue combo #120 (seed 20260926) -- perspective keystone /
-- corner-pin + posterization (bit-depth reduction per channel).  Three
-- knobs each; the switches and the slider decide how they combine.
--
--   K1 Top      width of the picture at the top (25..225%, glided)
--   K2 Bottom   width of the picture at the bottom (25..225%, glided)
--   K3 Slide    horizontal slide, bipolar, +-1/2 of the width (glided)
--   K4 Luma     luma levels: 2 / 3 / 4 / 5 / 6 / 8 / 16 / full
--   K5 Chroma   colour strengths from grey to full: 2 / 3 / 4 / 5 / 6 / 8 /
--               16 / full; on 2 and 3 any clear colour is pushed out to a
--               strong flat one instead of dropped to grey
--   K6 Dither   dither amount (0..100% of a step, centred)
--
--   S7  Edges   outside the picture: edge fill / mirrored (tiles forever)
--   S8  Order   dither keyed to the source (cells stretch with the
--               keystone) / to the screen (cells stay put)
--   S9  Ramp    the luma thresholds rise and fall with each row's scale:
--               the shades drift down the trapezoid as its shape moves
--   S10 Dither  2x2 Bayer / alternate lines
--   S11 Chroma  posterized / kept
--   P12 Tilt    rotates the trapezoid: top wide .. bottom wide (glided);
--               either end takes the narrow side down to 1/16 of the screen
--
-- Keystone: each row's width is interpolated linearly top -> bottom (so
-- the sides are straight), and a per-line restoring divider turns it into
-- the Q12 source step 1/width.  A DDA walks the source line one row late
-- out of a dual-bank line buffer.  Fill clamps the source x into the
-- line's C_EDGE inset (the fill is the line's own edge pixel); Mirror runs
-- the DDA modulo 2W' (W' = the inset width) and reflects the upper half,
-- so the picture tiles mirrored at any width.
--
-- Posterize (read side, one quantizer for both orders -- a point-sampled
-- gather commutes with a per-pixel quantizer, so only the dither cell
-- coordinates differ; the quantizer is Shearposter's): luma normalized
-- ((y-64)*1.168), times the number of levels N, plus dither and Ramp in
-- parts of a level; the top 4 bits are the level k, shown as k/(N-1) of
-- black..white and scaled back by 0.695 (64 + 13/16 of the 0.855 range:
-- white ~775, the HD HDMI bar guard's luma scale folded in).  Chroma is a
-- sign and a strength about 512 (greys stay grey), 0..448 in N steps; Full
-- and Keep pass the strength itself.  Dither offsets are centred ((2b-3)/8
-- of a level, lines +-1/4) and cells are 2 px wide so the [1 2 1] guard does
-- not flatten them.
--
-- HARDWARE CONTRACTS: blanking gate; one latency (20) in all modes; banks
-- latched per line at the avid rise; U/V swapped on rows whose
-- hsync->avid parity differs from the stored row's (each row replays the
-- row above -- drape v1.3); output conditioning ([1 2 1] on Y/U/V, luma
-- white ~775 -- damier v0.4.4: dithered posterize steps are full-swing
-- pixel edges that move with the keystone; at 2-4 chroma levels a 9-tap
-- [1 2 2 2 2 2 2 2 1]/16 replaces the chroma [1 2 1] -- v0.2.0 still barred
-- there; the line's first and last pixel are their own neighbours in both);
-- no_rw_check on every RAM (a bank is only read while the other is written;
-- the write bank's read data is discarded); width latched once a field; per-frame and per-line
-- maths in hblank/vblank sequencers, one op per state.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture trapquant of program_top is
    -- data_in -> data_out latency is 20 clocks, a multiple of 4 as the SDK
    -- requires; must match processing_delay_clks in the TOML.
    constant C_PROCESSING_DELAY_CLKS : natural := 20;

    constant C_LAT  : integer := 20;
    constant C_EDGE : integer := 12;

    -- line buffers: Y full rate, U/V every other pixel at 8 bits
    type t_lb_y is array (0 to 2047) of std_logic_vector(9 downto 0);
    type t_lb_c is array (0 to 1023) of std_logic_vector(7 downto 0);
    signal lbY0, lbY1 : t_lb_y := (others => "0001000000");
    signal lbU0, lbU1 : t_lb_c := (others => x"80");
    signal lbV0, lbV1 : t_lb_c := (others => x"80");
    attribute no_rw_check : boolean;
    attribute no_rw_check of lbY0 : signal is true;
    attribute no_rw_check of lbY1 : signal is true;
    attribute no_rw_check of lbU0 : signal is true;
    attribute no_rw_check of lbU1 : signal is true;
    attribute no_rw_check of lbV0 : signal is true;
    attribute no_rw_check of lbV1 : signal is true;
    signal s_rdY0, s_rdY1 : std_logic_vector(9 downto 0) := (others => '0');
    signal s_rdU0, s_rdU1 : std_logic_vector(7 downto 0) := x"80";
    signal s_rdV0, s_rdV1 : std_logic_vector(7 downto 0) := x"80";

    signal s_k_top, s_k_bot, s_k_slide, s_k_lbits, s_k_cbits, s_k_dith : unsigned(9 downto 0);
    signal s_p_tilt : unsigned(9 downto 0);
    -- switches, registered once (1-bit flags into the pixel path)
    signal s_mir, s_scr, s_rmp, s_lns, s_ckp : std_logic := '0';

    -- K4 / K5 steps 0..7 = 2 / 3 / 4 / 5 / 6 / 8 / 16 levels / full
    signal s_live_l, s_live_c : std_logic := '0';     -- the knob has shown a real position
    signal s_zl, s_zc : unsigned(2 downto 0) := to_unsigned(6, 3);

    -- per frame (vblank sequencer)
    signal s_saw_active : std_logic := '0';
    signal s_vstep  : unsigned(5 downto 0) := (others => '1');
    signal s_dq     : unsigned(20 downto 0) := (others => '0');
    signal s_dr     : unsigned(11 downto 0) := (others => '0');
    signal s_dbit   : unsigned(4 downto 0) := (others => '0');
    signal s_inv_h  : unsigned(12 downto 0) := to_unsigned(970, 13);    -- 2^20 / height
    -- glided knobs, 10.4 fixed point
    signal s_g_top  : unsigned(13 downto 0) := to_unsigned(484 * 16, 14);
    signal s_g_bot  : unsigned(13 downto 0) := to_unsigned(289 * 16, 14);
    signal s_g_sld  : unsigned(13 downto 0) := to_unsigned(512 * 16, 14);
    signal s_g_tlt  : unsigned(13 downto 0) := to_unsigned(512 * 16, 14);
    signal s_fw     : unsigned(10 downto 0) := to_unsigned(480, 11);    -- field-latched width
    signal s_cx     : unsigned(9 downto 0) := to_unsigned(240, 10);
    signal s_hi_e   : unsigned(10 downto 0) := to_unsigned(467, 11);    -- fw - 1 - C_EDGE
    signal s_wp     : unsigned(10 downto 0) := to_unsigned(456, 11);    -- W' = fw - 2 C_EDGE
    signal s_rref   : unsigned(11 downto 0) := to_unsigned(923, 12);    -- 2W' - 1 + C_EDGE
    signal s_2wp    : signed(26 downto 0) := (others => '0');           -- 2W' << 12
    signal s_zlf, s_zcf : unsigned(2 downto 0) := to_unsigned(6, 3);     -- per frame; chroma 7 also with Keep
    signal s_lmax   : signed(5 downto 0) := to_signed(15, 6);            -- luma levels - 1
    signal s_lnsf   : std_logic := '0';
    signal s_w1, s_w2 : unsigned(14 downto 0) := to_unsigned(4096, 15); -- knob widths, Q12
    signal s_tq     : signed(15 downto 0) := (others => '0');           -- tilt, Q12 (+-1.0)
    signal s_tup    : std_logic := '0';                                 -- tilt past the middle: the top is the narrow side
    signal s_ta     : unsigned(12 downto 0) := (others => '0');         -- tilt beyond +-0.78, 10.4 knob counts
    signal s_te     : unsigned(7 downto 0) := (others => '0');          -- the same, 0 .. 0.98
    signal s_top, s_bot : unsigned(14 downto 0) := to_unsigned(4096, 15);
    signal s_dtb    : signed(15 downto 0) := (others => '0');
    signal s_dsc    : signed(21 downto 0) := (others => '0');           -- per-line width step, Q24
    signal s_slq    : signed(26 downto 0) := (others => '0');           -- slide, Q12 px
    signal s_cxsl   : signed(26 downto 0) := (others => '0');           -- cx << 12 + slide
    signal s_amt    : unsigned(7 downto 0) := (others => '0');
    -- shared per-frame multiplier: operands registered one state ahead,
    -- product free-running and split on B; valid three states after set
    signal s_ma     : signed(15 downto 0) := (others => '0');
    signal s_mb     : unsigned(12 downto 0) := (others => '0');
    signal s_mph    : signed(23 downto 0) := (others => '0');
    signal s_mpl    : signed(22 downto 0) := (others => '0');
    signal s_mp     : signed(29 downto 0) := (others => '0');
    -- dither by Bayer cell b, in 1/1024 of a level: luma offsets, chroma
    -- rounding + offset (offsets smaller on 2 and 3 levels)
    type t_dl is array (0 to 3) of signed(10 downto 0);
    type t_dc is array (0 to 3) of unsigned(9 downto 0);
    signal s_dl : t_dl := (others => (others => '0'));
    signal s_dc : t_dc := (others => to_unsigned(512, 10));
    signal s_da, s_db : unsigned(9 downto 0) := (others => '0');        -- the two chroma offsets
    signal s_cr : unsigned(9 downto 0) := to_unsigned(512, 10);         -- chroma rounding

    -- per line (hblank sequencer, started one clock after the avid fall,
    -- the vsync edge, or the end of the frame sequence)
    signal s_lgo    : std_logic := '0';
    signal s_lst    : unsigned(4 downto 0) := (others => '1');
    signal s_acc_s  : signed(28 downto 0) := (others => '0');           -- width offset, Q24
    signal s_wrow   : unsigned(18 downto 0) := to_unsigned(65536, 19);  -- row width, Q16
    signal s_r      : unsigned(18 downto 0) := (others => '0');
    signal s_q      : unsigned(16 downto 0) := (others => '0');
    signal s_step   : unsigned(16 downto 0) := to_unsigned(4096, 17);   -- source px per screen px, Q12
    signal s_cxs_h  : unsigned(19 downto 0) := (others => '0');
    signal s_cxs_l  : unsigned(16 downto 0) := (others => '0');
    signal s_cxs    : unsigned(26 downto 0) := (others => '0');
    signal s_s0     : signed(27 downto 0) := (others => '0');
    signal s_src0   : signed(27 downto 0) := (others => '0');           -- DDA preload
    signal s_stepm  : signed(27 downto 0) := (others => '0');           -- step - 2W' (mirror wrap)
    signal s_phi    : signed(10 downto 0) := (others => '0');           -- Ramp threshold shift, 1/1024 level

    signal s_rx : unsigned(10 downto 0) := (others => '0');
    signal s_in_y, s_in_u, s_in_v : unsigned(9 downto 0) := (others => '0');
    signal s_wr_x : unsigned(10 downto 0) := (others => '0');          -- x of the s_in pixel (stage 1)
    signal s_prev_hsync_n, s_prev_vsync_n, s_prev_avid : std_logic := '1';
    signal s_line, s_height, s_line_width : unsigned(10 downto 0) := to_unsigned(270, 11);
    signal s_wpar, s_lw, s_lpar : std_logic := '0';
    -- hsync->avid parity of this line and of each bank's capture line
    signal s_hpar, s_line_par, s_cap_par0, s_cap_par1, s_rowswap : std_logic := '0';

    -- read side
    signal s_acc  : signed(27 downto 0) := (others => '0');            -- 2: source x (Q12)
    signal s_addr : unsigned(10 downto 0) := to_unsigned(C_EDGE, 11);  -- 3
    signal s_xb2, s_xb3, s_xb4, s_ab4 : std_logic := '0';
    type t_b is array (5 to 9) of unsigned(1 downto 0);
    signal s_b : t_b := (others => (others => '0'));                   -- dither cell
    signal s_wet_y : unsigned(9 downto 0) := to_unsigned(64, 10);
    type t_uv10 is array (0 to 1) of unsigned(9 downto 0);              -- (0) = U, (1) = V
    signal s_wet_c : t_uv10 := (others => to_unsigned(512, 10));
    -- luma
    signal s_a6  : unsigned(9 downto 0) := (others => '0');
    signal s_n17 : unsigned(10 downto 0) := (others => '0');
    signal s_n27 : unsigned(6 downto 0) := (others => '0');
    signal s_yn8, s_t9, s_t10, s_t11 : unsigned(9 downto 0) := (others => '0');
    signal s_p9  : unsigned(13 downto 0) := (others => '0');            -- luma x levels, level = p / 1024
    signal s_o9  : signed(11 downto 0) := (others => '0');              -- dither + Ramp
    signal s_s10 : signed(15 downto 0) := (others => '0');
    signal s_k11 : unsigned(3 downto 0) := (others => '0');             -- level
    signal s_rep12 : unsigned(9 downto 0) := (others => '0');
    signal s_p113 : unsigned(9 downto 0) := (others => '0');
    signal s_p213 : unsigned(6 downto 0) := (others => '0');
    signal s_y14, s_y15 : unsigned(9 downto 0) := to_unsigned(64, 10);
    -- output conditioning: luma [1 2 1] window, g1 the centre
    signal s_g1y, s_g2y : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_y17, s_y18, s_y19, s_y20 : unsigned(9 downto 0) := to_unsigned(64, 10);
    -- chroma as sign and strength about 512
    type t_neg is array (6 to 11) of std_logic_vector(1 downto 0);
    signal s_neg : t_neg := (others => (others => '0'));
    type t_m9 is array (0 to 1) of unsigned(8 downto 0);
    type t_m12 is array (0 to 1) of unsigned(11 downto 0);
    type t_m14 is array (0 to 1) of unsigned(13 downto 0);
    type t_md is array (7 to 10) of t_m9;
    type t_k4 is array (0 to 1) of unsigned(3 downto 0);
    signal s_m6, s_mn8 : t_uv10 := (others => (others => '0'));
    signal s_md  : t_md := (others => (others => (others => '0')));
    signal s_mn7 : t_m12 := (others => (others => '0'));
    signal s_mp9 : t_m14 := (others => (others => '0'));
    signal s_ck10 : t_k4 := (others => (others => '0'));
    signal s_mk11 : t_m9 := (others => (others => '0'));
    -- chroma delay line, s_cu(k) = chroma of the stage-k pixel
    type t_c is array (12 to 20) of unsigned(9 downto 0);
    signal s_cu, s_cv : t_c := (others => to_unsigned(512, 10));
    -- chroma: [1 2 1] or [1 2 2 2 2 2 2 2 1]/16 (2 .. 4 levels):
    -- running 8-sums of s_cu(13..20), plus the previous sum
    signal s_heavy : std_logic := '0';
    signal s_ru, s_ru1, s_rv, s_rv1 : unsigned(12 downto 0) := to_unsigned(4096, 13);
    signal s_yu18, s_yv18 : unsigned(13 downto 0) := to_unsigned(8192, 14);
    signal s_tu18, s_tv18 : unsigned(11 downto 0) := to_unsigned(2048, 12);
    signal s_u19, s_v19, s_u20, s_v20 : unsigned(9 downto 0) := to_unsigned(512, 10);

    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_hsync_sr : t_bit_shift := (others => '1');
    signal s_vsync_sr : t_bit_shift := (others => '1');
    signal s_field_sr : t_bit_shift := (others => '1');
    signal s_avid_sr  : t_bit_shift := (others => '0');               -- s_avid_sr(k) = avid of the stage-(k+1) pixel

    -- labelled 8-step knob: the firmware loads a labelled default as its
    -- label INDEX (0..7), which counts only until the knob has been at a real
    -- position (live); otherwise the zone, changing only 12 counts inside a
    -- new zone so a pot resting on a boundary can't flicker
    function f_zone(v : unsigned(9 downto 0); cur : unsigned(2 downto 0); live : std_logic) return unsigned is
        variable z  : unsigned(2 downto 0);
        variable lo : unsigned(6 downto 0);
    begin
        if v < 8 and live = '0' then
            return v(2 downto 0);
        end if;
        z := v(9 downto 7); lo := v(6 downto 0);
        if (lo >= 12 or z = 0) and (lo <= 115 or z = 7) then
            return z;
        end if;
        return cur;
    end function;

    -- the quantizer (as in Shearposter).  Steps 0..6 = 2 / 3 / 4 / 5 / 6 / 8 /
    -- 16 levels, 7 = full.  Luma level k of N -> k x 1023 / (N-1)
    function f_lrep(z : unsigned(2 downto 0); k : unsigned(3 downto 0)) return unsigned is
        type t_n is array (0 to 7) of integer range 1 to 15;
        constant C_N1 : t_n := (1, 2, 3, 4, 5, 7, 15, 15);
        type t_r is array (0 to 127) of unsigned(9 downto 0);
        function f_tab return t_r is
            variable t : t_r;
            variable n : integer;
        begin
            for i in 0 to 127 loop
                n := ((i mod 16) * 1023) / C_N1(i / 16);
                if n > 1023 then n := 1023; end if;
                t(i) := to_unsigned(n, 10);
            end loop;
            return t;
        end function;
        constant C_TAB : t_r := f_tab;
    begin
        return C_TAB(to_integer(z & k));
    end function;
    -- colour strength k of N -> k x 448 / (N-1)
    function f_crep(z : unsigned(2 downto 0); k : unsigned(3 downto 0)) return unsigned is
        type t_n is array (0 to 7) of integer range 1 to 15;
        constant C_N1 : t_n := (1, 2, 3, 4, 5, 7, 15, 15);
        type t_r is array (0 to 127) of unsigned(8 downto 0);
        function f_tab return t_r is
            variable t : t_r;
            variable n : integer;
        begin
            for i in 0 to 127 loop
                n := ((i mod 16) * 448 + C_N1(i / 16) / 2) / C_N1(i / 16);
                if n > 448 then n := 448; end if;
                t(i) := to_unsigned(n, 9);
            end loop;
            return t;
        end function;
        constant C_TAB : t_r := f_tab;
    begin
        return C_TAB(to_integer(z & k));
    end function;
    -- x (levels): two shifted terms, no step has more
    function f_xn(v : unsigned(9 downto 0); z : unsigned(2 downto 0)) return unsigned is
        variable a, b : unsigned(13 downto 0);
    begin
        case to_integer(z) is
            when 0 | 1  => a := shift_left(resize(v, 14), 1);          -- 2, 3
            when 2 | 3 | 4 => a := shift_left(resize(v, 14), 2);       -- 4, 5, 6
            when 5      => a := shift_left(resize(v, 14), 3);          -- 8
            when others => a := shift_left(resize(v, 14), 4);          -- 16
        end case;
        case to_integer(z) is
            when 1 | 3  => b := resize(v, 14);
            when 4      => b := shift_left(resize(v, 14), 1);
            when others => b := (others => '0');
        end case;
        return a + b;
    end function;
    -- x (levels - 1)
    function f_xn1(v : unsigned(9 downto 0); z : unsigned(2 downto 0)) return unsigned is
        variable a, b : unsigned(13 downto 0);
    begin
        case to_integer(z) is
            when 0      => a := resize(v, 14);                         -- 1
            when 1 | 2  => a := shift_left(resize(v, 14), 1);          -- 2, 3
            when 3 | 4  => a := shift_left(resize(v, 14), 2);          -- 4, 5
            when 5      => a := shift_left(resize(v, 14), 3);          -- 8 - 1
            when others => a := shift_left(resize(v, 14), 4);          -- 16 - 1
        end case;
        case to_integer(z) is
            when 2 | 4  => b := resize(v, 14);
            when 5 | 6 | 7 => b := unsigned(-signed(resize(v, 14)));
            when others => b := (others => '0');
        end case;
        return a + b;
    end function;

    -- one glide step: cur + (knob*16 - cur) / 4
    function f_glide(cur : unsigned(13 downto 0); k : unsigned(9 downto 0)) return unsigned is
        variable v_t, v_c : signed(14 downto 0);
    begin
        v_t := signed(resize(k & "0000", 15));
        v_c := signed(resize(cur, 15));
        v_c := v_c + shift_right(v_t - v_c, 2);
        return unsigned(v_c(13 downto 0));
    end function;

begin

    s_k_top   <= unsigned(registers_in(0));
    s_k_bot   <= unsigned(registers_in(1));
    s_k_slide <= unsigned(registers_in(2));
    s_k_lbits <= unsigned(registers_in(3));
    s_k_cbits <= unsigned(registers_in(4));
    s_k_dith  <= unsigned(registers_in(5));
    s_p_tilt  <= unsigned(registers_in(7));

    p_ctrl : process(clk)
        variable v_r   : unsigned(12 downto 0);
        variable v_lo, v_hi : unsigned(12 downto 0);
        variable v_w   : signed(20 downto 0);
        variable v_dv  : unsigned(18 downto 0);
        variable v_t   : signed(15 downto 0);
        variable v_f   : unsigned(9 downto 0);
        variable v_e1, v_e2, v_e3 : signed(10 downto 0);
    begin
        if rising_edge(clk) then
            s_in_y <= unsigned(data_in.y); s_in_u <= unsigned(data_in.u); s_in_v <= unsigned(data_in.v);
            s_prev_hsync_n <= data_in.hsync_n; s_prev_vsync_n <= data_in.vsync_n; s_prev_avid <= data_in.avid;
            if data_in.avid = '1' then s_rx <= s_rx + 1; s_saw_active <= '1'; else s_rx <= (others => '0'); end if;
            if s_avid_sr(0) = '1' then s_wr_x <= s_wr_x + 1; else s_wr_x <= (others => '0'); end if;

            s_mir <= registers_in(6)(0);
            s_scr <= registers_in(6)(1);
            s_rmp <= registers_in(6)(2);
            s_lns <= registers_in(6)(3);
            s_ckp <= registers_in(6)(4);

            -- K4 / K5 steps
            if s_k_lbits >= 8 then s_live_l <= '1'; end if;
            if s_k_cbits >= 8 then s_live_c <= '1'; end if;
            s_zl <= f_zone(s_k_lbits, s_zl, s_live_l);
            s_zc <= f_zone(s_k_cbits, s_zc, s_live_c);

            -- free-running per-frame product (operands registered one state ahead)
            s_mph <= s_ma * signed('0' & s_mb(12 downto 6));
            s_mpl <= s_ma * signed('0' & s_mb(5 downto 0));
            s_mp  <= shift_left(resize(s_mph, 30), 6) + resize(s_mpl, 30);
            -- free-running per-line product cx * step, split on step
            s_cxs_h <= s_cx * s_step(16 downto 7);
            s_cxs_l <= s_cx * s_step(6 downto 0);
            s_cxs   <= shift_left(resize(s_cxs_h, 27), 7) + resize(s_cxs_l, 27);

            s_lgo <= '0';

            -- per frame: inverse height (2^20 / height, 21-step restoring
            -- divider), glides, dither offsets, the row-width endpoints, slide
            case to_integer(s_vstep) is
                when 0 =>
                    s_dq <= (others => '0'); s_dr <= (others => '0'); s_dbit <= to_unsigned(20, 5);
                    s_fw <= s_line_width;
                    s_zlf <= s_zl; s_lnsf <= s_lns; s_amt <= s_k_dith(9 downto 2);
                    if s_ckp = '1' then s_zcf <= "111"; else s_zcf <= s_zc; end if;
                    s_vstep <= s_vstep + 1;
                when 1 to 21 =>
                    -- numerator 2^20: bit 20 is 1, all lower bits 0
                    if s_dbit = 20 then v_r := (s_dr(11 downto 0) & '1'); else v_r := (s_dr(11 downto 0) & '0'); end if;
                    if v_r >= resize(s_height, 13) then
                        s_dr <= resize(v_r - resize(s_height, 13), 12);
                        s_dq <= s_dq(19 downto 0) & '1';
                    else
                        s_dr <= v_r(11 downto 0);
                        s_dq <= s_dq(19 downto 0) & '0';
                    end if;
                    s_dbit <= s_dbit - 1;
                    s_vstep <= s_vstep + 1;
                when 22 =>
                    s_inv_h <= s_dq(12 downto 0);
                    s_g_top <= f_glide(s_g_top, s_k_top);
                    s_g_bot <= f_glide(s_g_bot, s_k_bot);
                    s_g_sld <= f_glide(s_g_sld, s_k_slide);
                    s_g_tlt <= f_glide(s_g_tlt, s_p_tilt);
                    s_cx   <= s_fw(10 downto 1);
                    s_hi_e <= s_fw - (C_EDGE + 1);
                    s_wp   <= s_fw - 2 * C_EDGE;
                    case to_integer(s_zlf) is
                        when 5      => s_lmax <= to_signed(7, 6);
                        when 6 | 7  => s_lmax <= to_signed(15, 6);
                        when others => s_lmax <= signed(resize(s_zlf, 6)) + 1;
                    end case;
                    -- offsets: Bayer (2b-3)/8 of a level, Lines +-1/4; the chroma
                    -- of 2 and 3 levels takes an 8th and a 4th of that
                    s_da <= "000" & s_amt(7 downto 1);
                    if s_lnsf = '1' then s_da <= "00" & s_amt; s_db <= "00" & s_amt;
                    else s_db <= resize(s_amt, 10) + resize(s_amt(7 downto 1), 10); end if;
                    s_vstep <= s_vstep + 1;
                when 23 =>
                    -- width = 0.25 + k/512 (Q12: 1024 + 8k); tilt = (p - 512)/512
                    s_w1 <= 1024 + resize(s_g_top(13 downto 1), 15);
                    s_w2 <= 1024 + resize(s_g_bot(13 downto 1), 15);
                    s_tq <= shift_right(signed(resize(s_g_tlt, 16)) - 8192, 1);
                    s_rref <= (s_wp & '0') + (C_EDGE - 1);
                    s_2wp <= shift_left(resize(signed('0' & s_wp), 27), 13);
                    v_t := signed(resize(s_g_tlt, 16)) - 8192;
                    s_tup <= not v_t(15);
                    if v_t < 0 then v_t := -v_t; end if;
                    v_t := v_t - 6400;
                    if v_t < 0 then s_ta <= (others => '0'); else s_ta <= unsigned(v_t(12 downto 0)); end if;
                    v_e1 := signed(resize(s_da, 11)); v_e3 := signed(resize(s_db, 11));
                    if s_lnsf = '1' then s_dl <= (-v_e1, v_e1, -v_e1, v_e1);
                    else s_dl <= (-v_e3, -v_e1, v_e1, v_e3); end if;
                    -- chroma goes up a level at 1/2 of a step; on 2 and 3 levels
                    -- already at ~40 codes from grey, or hardly any colour is left
                    case to_integer(s_zcf) is
                        when 0      => s_cr <= to_unsigned(933, 10); s_da <= shift_right(s_da, 3); s_db <= shift_right(s_db, 3);
                        when 1      => s_cr <= to_unsigned(842, 10); s_da <= shift_right(s_da, 2); s_db <= shift_right(s_db, 2);
                        when others => s_cr <= to_unsigned(512, 10);
                    end case;
                    s_vstep <= s_vstep + 1;
                when 24 =>
                    -- P12 up narrows the top and widens the bottom; floor 6%
                    v_t := signed(resize(s_w1, 16)) - s_tq;
                    if v_t < 256 then s_top <= to_unsigned(256, 15); else s_top <= unsigned(v_t(14 downto 0)); end if;
                    v_t := signed(resize(s_w2, 16)) + s_tq;
                    if v_t < 256 then s_bot <= to_unsigned(256, 15); else s_bot <= unsigned(v_t(14 downto 0)); end if;
                    s_te <= s_ta(10 downto 3) + resize(s_ta(10 downto 6), 8);
                    if s_lnsf = '1' then s_dc <= (s_cr - s_da, s_cr + s_da, s_cr - s_da, s_cr + s_da);
                    else s_dc <= (s_cr - s_db, s_cr - s_da, s_cr + s_da, s_cr + s_db); end if;
                    s_vstep <= s_vstep + 1;
                when 25 =>
                    -- the last fifth of the tilt takes the narrow side down to 6%,
                    -- whatever K1 and K2 are
                    if s_tup = '1' then s_ma <= signed(resize(s_top, 16)) - 256; else s_ma <= signed(resize(s_bot, 16)) - 256; end if;
                    s_mb <= resize(s_te, 13);
                    s_vstep <= s_vstep + 1;
                when 28 =>
                    if s_tup = '1' then s_top <= s_top - unsigned(s_mp(22 downto 8));
                    else s_bot <= s_bot - unsigned(s_mp(22 downto 8)); end if;
                    s_vstep <= s_vstep + 1;
                when 29 =>
                    s_dtb <= signed(resize(s_bot, 16)) - signed(resize(s_top, 16));
                    s_vstep <= s_vstep + 1;
                when 30 => s_ma <= s_dtb; s_mb <= s_inv_h; s_vstep <= s_vstep + 1;
                when 31 =>
                    s_ma <= signed(resize(s_g_sld, 16)) - 8192;               -- (k - 512) * 16
                    s_mb <= resize(s_fw, 13);
                    s_vstep <= s_vstep + 1;
                when 26 | 27 | 32 => s_vstep <= s_vstep + 1;
                when 33 =>
                    s_dsc <= resize(shift_right(s_mp, 8), 22);                 -- dtb * 2^12 / height, Q24
                    s_vstep <= s_vstep + 1;
                when 34 =>
                    s_slq <= resize(shift_right(s_mp, 2), 27);                 -- (k-512)/1024 * width, Q12
                    s_vstep <= s_vstep + 1;
                when 35 =>
                    s_cxsl <= shift_left(resize(signed('0' & s_cx), 27), 12) + s_slq;
                    s_lgo <= '1';                                              -- redo the line maths with the new frame
                    s_vstep <= (others => '1');
                when others => null;
            end case;

            -- per line: row width (linear top -> bottom), step = 2^28 / width
            -- (17-step restoring divider), DDA preload, Ramp shift
            case to_integer(s_lst) is
                when 0 =>
                    v_w := signed(resize(s_top & "0000", 21)) + resize(shift_right(s_acc_s, 8), 21);
                    s_wrow <= unsigned(v_w(18 downto 0));
                    s_lst <= s_lst + 1;
                when 1 =>
                    -- the quotient is < 2^17 (width >= 1/16), so bits 28..17 of
                    -- 2^28 leave the remainder 2^11
                    s_r <= to_unsigned(2048, 19); s_q <= (others => '0');
                    s_lst <= s_lst + 1;
                when 2 to 18 =>
                    v_dv := s_r(17 downto 0) & '0';
                    if v_dv >= s_wrow then
                        s_r <= v_dv - s_wrow; s_q <= s_q(15 downto 0) & '1';
                    else
                        s_r <= v_dv; s_q <= s_q(15 downto 0) & '0';
                    end if;
                    s_lst <= s_lst + 1;
                when 19 => s_step <= s_q; s_lst <= s_lst + 1;
                when 20 => s_lst <= s_lst + 1;                                 -- cx * step settles
                when 21 =>
                    s_s0 <= resize(s_cxsl, 28) - signed(resize(s_step, 28));   -- one step early: the DDA adds it first
                    s_lst <= s_lst + 1;
                when 22 =>
                    -- src0 = (cx + slide - cx * step) - step, Q12
                    s_s0 <= s_s0 - signed(resize(s_cxs, 28));
                    s_stepm <= signed(resize(s_step, 28)) - resize(s_2wp, 28);
                    -- Ramp: the thresholds rise and fall by half a level, twice
                    -- per unit of scale (no jump back, so no seams)
                    v_f := s_step(9 downto 0);
                    if s_step(10) = '1' then v_f := not v_f; end if;
                    if s_rmp = '0' then s_phi <= (others => '0');
                    else s_phi <= signed('0' & v_f) - 512; end if;
                    s_lst <= s_lst + 1;
                when 23 =>
                    if s_mir = '1' then s_s0 <= s_s0 - C_EDGE * 4096; end if;
                    s_lst <= s_lst + 1;
                when 24 to 28 =>
                    -- mirror: fold into [0, 2W') (up to 5 of them at 1/16 width)
                    if s_mir = '1' and s_s0 < 0 then s_s0 <= s_s0 + resize(s_2wp, 28); end if;
                    s_lst <= s_lst + 1;
                when 29 =>
                    if s_mir = '1' and s_s0 >= resize(s_2wp, 28) then s_s0 <= s_s0 - resize(s_2wp, 28); end if;
                    s_lst <= s_lst + 1;
                when 30 =>
                    s_src0 <= s_s0;
                    s_lst <= (others => '1');
                when others => null;
            end case;

            -- line events
            s_hpar <= not s_hpar;
            if s_prev_avid = '0' and data_in.avid = '1' then
                -- this line writes bank s_wpar and reads the other (the line above)
                s_lw <= s_wpar;
                s_lpar <= s_line(0);
                s_line_par <= s_hpar;
                if s_wpar = '1' then s_cap_par1 <= s_hpar; else s_cap_par0 <= s_hpar; end if;
            end if;
            if s_lw = '1' then s_rowswap <= s_line_par xor s_cap_par0;
            else s_rowswap <= s_line_par xor s_cap_par1; end if;
            if s_prev_avid = '1' and data_in.avid = '0' then
                s_line_width <= s_rx; s_line <= s_line + 1; s_height <= s_line + 1;
                s_acc_s <= s_acc_s + resize(s_dsc, 29);
                s_lgo <= '1';
            end if;
            if data_in.hsync_n = '0' and s_prev_hsync_n = '1' then
                s_hpar <= '0';
                s_wpar <= not s_wpar;
            end if;
            if data_in.vsync_n = '0' and s_prev_vsync_n = '1' then
                s_line <= (others => '0'); s_wpar <= '0'; s_acc_s <= (others => '0');
                s_lgo <= '1';
                if s_saw_active = '1' then s_vstep <= (others => '0'); end if;
                s_saw_active <= '0';
            end if;
            if s_lgo = '1' then s_lst <= (others => '0'); end if;

            s_hsync_sr(0) <= data_in.hsync_n; s_vsync_sr(0) <= data_in.vsync_n;
            s_field_sr(0) <= data_in.field_n; s_avid_sr(0)  <= data_in.avid;
            for i in 1 to C_LAT - 1 loop
                s_hsync_sr(i) <= s_hsync_sr(i - 1); s_vsync_sr(i) <= s_vsync_sr(i - 1);
                s_field_sr(i) <= s_field_sr(i - 1); s_avid_sr(i)  <= s_avid_sr(i - 1);
            end loop;
        end if;
    end process p_ctrl;

    p_addr : process(clk)
        variable v_a, v_b : signed(27 downto 0);
        variable v_si : signed(15 downto 0);
        variable v_u  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- 2: DDA (preloaded during blanking).  Mirror runs modulo 2W'.
            if s_avid_sr(0) = '0' then
                s_acc <= s_src0;
            else
                v_a := s_acc + signed(resize(s_step, 28));
                v_b := s_acc + s_stepm;
                if s_mir = '1' and v_b >= 0 then s_acc <= v_b; else s_acc <= v_a; end if;
            end if;
            s_xb2 <= s_wr_x(1);
            -- 3: address.  Fill: clamp into the C_EDGE inset.  Mirror: reflect
            --    the upper half of [0, 2W'), offset into the inset.
            v_si := s_acc(27 downto 12);
            v_u  := unsigned(s_acc(23 downto 12));
            if s_mir = '1' then
                if v_u >= s_wp then s_addr <= resize(s_rref - v_u, 11);
                else s_addr <= resize(v_u + C_EDGE, 11); end if;
            elsif v_si < C_EDGE then s_addr <= to_unsigned(C_EDGE, 11);
            elsif v_si > signed(resize(s_hi_e, 16)) then s_addr <= s_hi_e;
            else s_addr <= unsigned(v_si(10 downto 0)); end if;
            s_xb3 <= s_xb2;
            -- 4: (RAM read) dither cell x: 2-px cells of the source or the screen
            s_xb4 <= s_xb3;
            s_ab4 <= s_addr(1);
        end if;
    end process p_addr;

    p_lbY0 : process(clk)
    begin
        if rising_edge(clk) then
            s_rdY0 <= lbY0(to_integer(s_addr));
            if s_avid_sr(0) = '1' and s_lw = '0' then lbY0(to_integer(s_wr_x)) <= std_logic_vector(s_in_y); end if;
        end if;
    end process;
    p_lbY1 : process(clk)
    begin
        if rising_edge(clk) then
            s_rdY1 <= lbY1(to_integer(s_addr));
            if s_avid_sr(0) = '1' and s_lw = '1' then lbY1(to_integer(s_wr_x)) <= std_logic_vector(s_in_y); end if;
        end if;
    end process;
    p_lbU0 : process(clk)
    begin
        if rising_edge(clk) then
            s_rdU0 <= lbU0(to_integer(s_addr(10 downto 1)));
            if s_avid_sr(0) = '1' and s_lw = '0' then lbU0(to_integer(s_wr_x(10 downto 1))) <= std_logic_vector(s_in_u(9 downto 2)); end if;
        end if;
    end process;
    p_lbU1 : process(clk)
    begin
        if rising_edge(clk) then
            s_rdU1 <= lbU1(to_integer(s_addr(10 downto 1)));
            if s_avid_sr(0) = '1' and s_lw = '1' then lbU1(to_integer(s_wr_x(10 downto 1))) <= std_logic_vector(s_in_u(9 downto 2)); end if;
        end if;
    end process;
    p_lbV0 : process(clk)
    begin
        if rising_edge(clk) then
            s_rdV0 <= lbV0(to_integer(s_addr(10 downto 1)));
            if s_avid_sr(0) = '1' and s_lw = '0' then lbV0(to_integer(s_wr_x(10 downto 1))) <= std_logic_vector(s_in_v(9 downto 2)); end if;
        end if;
    end process;
    p_lbV1 : process(clk)
    begin
        if rising_edge(clk) then
            s_rdV1 <= lbV1(to_integer(s_addr(10 downto 1)));
            if s_avid_sr(0) = '1' and s_lw = '1' then lbV1(to_integer(s_wr_x(10 downto 1))) <= std_logic_vector(s_in_v(9 downto 2)); end if;
        end if;
    end process;

    p_pix : process(clk)
        variable v_bx : std_logic;
        variable v_c  : unsigned(9 downto 0);
        variable v_n  : unsigned(10 downto 0);
        variable v_q  : unsigned(13 downto 0);
        variable v_l  : signed(5 downto 0);
        variable v_sy : unsigned(11 downto 0);
        variable v_out : t_uv10;
    begin
        if rising_edge(clk) then
            -- 5: fetch the bank written by the line above; swap U/V when its
            --    hsync->avid parity differs from this line's.  Dither cell
            --    b = Bayer index of (2-px x cell, line parity).
            if s_lw = '0' then
                s_wet_y <= unsigned(s_rdY1);
                if s_rowswap = '1' then s_wet_c(0) <= unsigned(s_rdV1) & "00"; s_wet_c(1) <= unsigned(s_rdU1) & "00";
                else s_wet_c(0) <= unsigned(s_rdU1) & "00"; s_wet_c(1) <= unsigned(s_rdV1) & "00"; end if;
            else
                s_wet_y <= unsigned(s_rdY0);
                if s_rowswap = '1' then s_wet_c(0) <= unsigned(s_rdV0) & "00"; s_wet_c(1) <= unsigned(s_rdU0) & "00";
                else s_wet_c(0) <= unsigned(s_rdU0) & "00"; s_wet_c(1) <= unsigned(s_rdV0) & "00"; end if;
            end if;
            if s_scr = '1' then v_bx := s_xb4; else v_bx := s_ab4; end if;
            s_b(5) <= (v_bx xor s_lpar) & s_lpar;
            for i in 6 to 9 loop s_b(i) <= s_b(i - 1); end loop;

            -- LUMA 6: - black; 7: * 1.168 (= 1023/876) in two halves;
            -- 8: normalized 0..1023
            if s_wet_y < 64 then s_a6 <= (others => '0'); else s_a6 <= s_wet_y - 64; end if;
            s_n17 <= resize(s_a6, 11) + resize(shift_right(s_a6, 3), 11);
            s_n27 <= resize(shift_right(s_a6, 5), 7) + resize(shift_right(s_a6, 7), 7) + resize(shift_right(s_a6, 8), 7);
            v_n := s_n17 + resize(s_n27, 11);
            if v_n(10) = '1' then s_yn8 <= (others => '1'); else s_yn8 <= v_n(9 downto 0); end if;
            -- 9: x levels; dither + Ramp.  10: sum.  11: the level, 0 .. N-1
            s_p9 <= f_xn(s_yn8, s_zlf); s_t9 <= s_yn8;
            s_o9 <= resize(s_dl(to_integer(s_b(8))), 12) + resize(s_phi, 12);
            s_s10 <= signed(resize(s_p9, 16)) + resize(s_o9, 16); s_t10 <= s_t9;
            v_l := s_s10(15 downto 10);
            if v_l < 0 then s_k11 <= (others => '0');
            elsif v_l > s_lmax then s_k11 <= unsigned(s_lmax(3 downto 0));
            else s_k11 <= unsigned(v_l(3 downto 0)); end if;
            s_t11 <= s_t10;
            -- 12: level k of N -> k x 1023 / (N-1); full: the luma itself
            if s_zlf = 7 then s_rep12 <= s_t11; else s_rep12 <= f_lrep(s_zlf, s_k11); end if;
            -- 13, 14: back to video, 64 + rep * 0.695 (white ~775)
            s_p113 <= shift_right(s_rep12, 1) + shift_right(s_rep12, 3);
            s_p213 <= resize(shift_right(s_rep12, 4), 7) + resize(shift_right(s_rep12, 7), 7);
            s_y14 <= 64 + s_p113 + resize(s_p213, 10);
            -- 15: outside the line the last pixel stays: it is its own neighbour
            -- on the right in the smoothing
            if s_avid_sr(13) = '1' then s_y15 <= s_y14; end if;
            -- 16, 17: horizontal [1 2 1]/4 on Y (g1 the centre); the first pixel
            -- is its own neighbour on the left.  18, 19: wait for the chroma
            s_g1y <= s_y15;
            if s_avid_sr(15) = '0' then s_g2y <= s_y15; else s_g2y <= s_g1y; end if;
            v_sy := resize(s_g2y, 12) + shift_left(resize(s_g1y, 12), 1) + resize(s_y15, 12);
            s_y17 <= v_sy(11 downto 2);
            s_y18 <= s_y17; s_y19 <= s_y18;

            -- CHROMA 6: sign and strength about 512; 7, 8: strength x 2.28
            -- (0..448 -> 0..1023); 9: x (levels - 1); 10: + rounding / dither ->
            -- level; 11: level k of N -> k x 448 / (N-1), or the strength
            -- itself (Full, Keep)
            for i in 0 to 1 loop
                v_c := s_wet_c(i);
                s_neg(6)(i) <= not v_c(9);
                if v_c(9) = '1' then s_m6(i) <= '0' & v_c(8 downto 0);
                else s_m6(i) <= to_unsigned(512, 10) - v_c; end if;
                s_mn7(i) <= shift_left(resize(s_m6(i), 12), 1) + resize(s_m6(i)(9 downto 2), 12);
                if s_m6(i) > 448 then s_md(7)(i) <= to_unsigned(448, 9); else s_md(7)(i) <= s_m6(i)(8 downto 0); end if;
                v_n := resize(s_mn7(i), 11) + resize(s_md(7)(i)(8 downto 5), 11);
                if s_mn7(i) >= 1010 or v_n(10) = '1' then s_mn8(i) <= (others => '1'); else s_mn8(i) <= v_n(9 downto 0); end if;
                s_mp9(i) <= f_xn1(s_mn8(i), s_zcf);
                v_q := s_mp9(i) + s_dc(to_integer(s_b(9)));
                s_ck10(i) <= v_q(13 downto 10);
                if s_zcf = 7 then s_mk11(i) <= s_md(10)(i); else s_mk11(i) <= f_crep(s_zcf, s_ck10(i)); end if;
                if s_neg(11)(i) = '1' then v_out(i) := to_unsigned(512, 10) - s_mk11(i);
                else v_out(i) := to_unsigned(512, 10) + s_mk11(i); end if;
            end loop;
            for i in 7 to 11 loop s_neg(i) <= s_neg(i - 1); end loop;
            for i in 8 to 10 loop s_md(i) <= s_md(i - 1); end loop;
            -- 12: back to 512 +- strength; outside the line the last pixel stays
            if s_avid_sr(10) = '1' then s_cu(12) <= v_out(0); s_cv(12) <= v_out(1); end if;
            -- chroma smoothing, centred on the pixel at stage 17 (out at 18).
            -- With few levels the chroma jumps hundreds of codes and the dither
            -- flips it every 2 px: after [1 2 1] that still barred on HD HDMI
            -- (v0.2.0).  The 9-tap caps a full-swing step at 56/px and nulls the
            -- 2-px dither cells.  Running sums: R = sum of s_cu(13..20), loaded
            -- afresh at every line's first pixel (its own left neighbours).
            if s_avid_sr(11) = '1' and s_avid_sr(12) = '0' then
                for i in 13 to 20 loop s_cu(i) <= s_cu(12); s_cv(i) <= s_cv(12); end loop;
                s_ru <= s_cu(12) & "000"; s_rv <= s_cv(12) & "000";
            else
                for i in 13 to 20 loop s_cu(i) <= s_cu(i - 1); s_cv(i) <= s_cv(i - 1); end loop;
                s_ru <= s_ru + resize(s_cu(12), 13) - resize(s_cu(20), 13);
                s_rv <= s_rv + resize(s_cv(12), 13) - resize(s_cv(20), 13);
            end if;
            s_ru1 <= s_ru; s_rv1 <= s_rv;
            s_yu18 <= resize(s_ru, 14) + resize(s_ru1, 14);
            s_yv18 <= resize(s_rv, 14) + resize(s_rv1, 14);
            s_tu18 <= resize(s_cu(16), 12) + shift_left(resize(s_cu(17), 12), 1) + resize(s_cu(18), 12);
            s_tv18 <= resize(s_cv(16), 12) + shift_left(resize(s_cv(17), 12), 1) + resize(s_cv(18), 12);
            if s_zcf <= 2 then s_heavy <= '1'; else s_heavy <= '0'; end if;
            -- 19
            if s_heavy = '1' then
                s_u19 <= s_yu18(13 downto 4); s_v19 <= s_yv18(13 downto 4);
            else
                s_u19 <= s_tu18(11 downto 2); s_v19 <= s_tv18(11 downto 2);
            end if;
            -- 20: gate
            if s_avid_sr(18) = '1' then
                s_y20 <= s_y19; s_u20 <= s_u19; s_v20 <= s_v19;
            else
                s_y20 <= to_unsigned(64, 10); s_u20 <= to_unsigned(512, 10); s_v20 <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_pix;

    data_out.y       <= std_logic_vector(s_y20);
    data_out.u       <= std_logic_vector(s_u20);
    data_out.v       <= std_logic_vector(s_v20);
    data_out.hsync_n <= s_hsync_sr(C_LAT - 1);
    data_out.vsync_n <= s_vsync_sr(C_LAT - 1);
    data_out.field_n <= s_field_sr(C_LAT - 1);
    data_out.avid    <= s_avid_sr(C_LAT - 1);

end architecture trapquant;
