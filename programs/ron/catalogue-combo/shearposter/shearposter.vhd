-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- This file is part of Videomancer Community Programs.
-- See LICENSE file in the repository root for full license text.
--
-- Shearposter v0.2.0: catalogue combo #110 (seed 20260925) -- pixelation +
-- scanline shear / horizontal tearing + posterization.  The switches and the
-- slider decide how they combine.
--
--   K1 Cell     cell width 1 / 2 / 4 / 8 / 16 / 32 / 64 / 128 px (labelled)
--   K2 Rows     cell height 1 / 2 / 4 / 8 / 16 / 32 / 64 / 128 lines (labelled)
--   K3 Dither   2x2 ordered dither: Off / 2 / 4 / 8 / 16 / 32 / 64 px / Cell
--               (Cell = one threshold per cell, carried with the shear)
--   K4 Rate     Zigzag: waves down the frame, squared (0 = the whole frame
--               sways as one, top = an 8-line zigzag) / Tear: share of the
--               bands torn, straight (1/8 .. all).  Glided
--   K5 Luma     luma levels: 2 / 3 / 4 / 5 / 6 / 8 / 16 / full (labelled)
--   K6 Chroma   colour strengths from grey to full: 2 / 3 / 4 / 5 / 6 / 8 /
--               16 / full (labelled); on 2 and 3 any clear colour is pushed
--               out to a strong flat one instead of dropped to grey
--
--   S7  Shear   Zigzag (a triangle wave rolling down the frame: straight shear
--               segments) / Tear (bands of 16, 32 or 64 lines, each with a
--               random offset it holds for 4 frames of 1080p30, then jumps)
--   S8  Shift   Free / Cells (offsets rounded to whole cells: the cell grid
--               stays on the screen and the picture steps a cell at a time)
--   S9  Cells   Lean (every line takes its own offset: cells lean) / Slide
--               (one offset per cell row: rows slide as rigid strips)
--   S10 Edges   Fill (the line's own edge pixel) / Mirror
--   S11 Colour  Together / Split (chroma shears the opposite way)
--   P12 Shear   amount, glided, squared: width/64 at 0 .. width/2 at 100%
--
-- v0.2.2 (2026-10-17): resolution scaling.  The read-address chain (x, the
-- shear, the edges, the cell grid) runs in virtual 1080-line units: x steps
-- 1.0 / 1.5 / 2.0 per pixel at 1080 / 720p / SD (SD = a 1440-wide 4:3
-- window), from the video timing ID; the cell centre is turned back into a
-- line-buffer pixel at the end (720p floor((2V+1)/3), SD V/2; 4 clocks), so
-- K1 cells keep their 1080 size relative to the screen height.  K2 Rows
-- count virtual lines (Q8 accumulator, 2 x 1080/486 per 480i field line)
-- and the zigzag steps step x (1080/active lines) per line, so SD cells and
-- waves are no longer twice as tall.  The shear amount is sized from 1920
-- units on the 4:3 SD window (sizes follow the screen height); the 12-px
-- edge inset stays 12 pixels.  The ordered dither stays at pixel scale.
-- 1080p is bit-identical; latency 20 -> 24.
--
-- Rows: every line is averaged along the line over a cell's width (a running
-- sum over 2^k pixels) and blended into one bank of a 2-bank line buffer (the
-- row's first line loads, the second counts 1/2, the others 1/4), so a cell
-- takes the mean of the camera over its width and the last few lines, not one
-- raw pixel.  The first line of the next cell row closes the bank; it is shown
-- from the line after, so the picture moves down 1 line at every Rows setting.
-- Each output line reads the closed bank at x + shear; the read is edge-filled
-- or mirrored about a C_EDGE inset, then held to the centre of its cell.
-- Posterize after the read so the dither stays on the screen grid: luma
-- normalized to the video range (black and white are always levels), chroma a
-- signed strength about 512 (greys stay grey).
--
-- The shear for a line is worked out in hblank by a per-line serial
-- shift-add multiply (wave x amplitude); the amplitude, the zigzag step and
-- the tear share by a free-running serial multiplier from the glided P12/K4.
--
-- HARDWARE CONTRACTS: blanking gate; one latency (24) in all modes; banks,
-- offsets and dither row latched per line at the avid rise; U/V swapped on
-- rows whose hsync->avid parity differs from their capture row's (every
-- row replays a stored line -- drape v1.3); output conditioning ([1 2 1] on
-- Y/U/V + luma scaled to white ~777, the damier v0.4.4 HD HDMI bar fix:
-- posterized, dithered steps that tear every field are the trigger profile);
-- no_rw_check on every RAM (the bank being written is read 4 columns ahead of
-- its write; the delay ring is read 1..128 behind its write).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture shearposter of program_top is
    -- data_in -> data_out latency is 24 clocks, a multiple of 4 as the SDK
    -- requires; must match processing_delay_clks in the TOML.
    constant C_PROCESSING_DELAY_CLKS : natural := 24;

    constant C_LAT   : integer := 24;
    constant C_EDGE  : integer := 12;     -- capture blanking columns kept out of every read
    constant C_SPEED : integer := 768;    -- zigzag roll per 1080p30 frame (16-bit phase): ~2.8 s a cycle

    type t_lb_y is array (0 to 2047) of std_logic_vector(9 downto 0);
    type t_lb_c is array (0 to 1023) of std_logic_vector(7 downto 0);
    signal lbY0, lbY1 : t_lb_y := (others => "0001000000");
    signal lbU0, lbU1 : t_lb_c := (others => x"80");
    signal lbV0, lbV1 : t_lb_c := (others => x"80");
    signal s_rdY0, s_rdY1 : std_logic_vector(9 downto 0) := (others => '0');
    signal s_rdU0, s_rdU1 : std_logic_vector(7 downto 0) := x"80";
    signal s_rdV0, s_rdV1 : std_logic_vector(7 downto 0) := x"80";
    -- the shown bank is never written; the other one is read 4 columns ahead
    -- of its write
    attribute no_rw_check : boolean;
    attribute no_rw_check of lbY0 : signal is true;
    attribute no_rw_check of lbY1 : signal is true;
    attribute no_rw_check of lbU0 : signal is true;
    attribute no_rw_check of lbU1 : signal is true;
    attribute no_rw_check of lbV0 : signal is true;
    attribute no_rw_check of lbV1 : signal is true;

    -- Resolution scaling (mondrian v1.0.2): per-mode steps from the timing ID.
    -- x step in half virtual units per pixel: 1080 2 (1.0), 720p 3 (1.5),
    -- SD 4 (2.0: 720 px span 1440 units, a 4:3 window of the 1080 canvas).
    function f_vstep_x(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 4 | 8 | 12 => return to_unsigned(4, 3);
            when 5 | 6 | 14     => return to_unsigned(3, 3);
            when others         => return to_unsigned(2, 3);
        end case;
    end function;
    -- y step in Q4.8 virtual units per FIELD line (1080 / active lines,
    -- doubled for interlaced modes).
    function f_vstep_y(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(1138, 12);  -- 480i: 2 x 1080/486
            when 4          => return to_unsigned(576, 12);   -- 480p: 1080/480
            when 8          => return to_unsigned(960, 12);   -- 576i: 2 x 1080/576
            when 12         => return to_unsigned(480, 12);   -- 576p: 1080/576
            when 5 | 6 | 14 => return to_unsigned(384, 12);   -- 720p: 1.5
            when 1 | 2 | 10 => return to_unsigned(512, 12);   -- 1080i: 2.0
            when others     => return to_unsigned(256, 12);   -- 1080p: 1.0
        end case;
    end function;

    type t_m7 is array (0 to 7) of unsigned(6 downto 0);
    constant C_MASK : t_m7 := ("0000000", "0000001", "0000011", "0000111", "0001111", "0011111", "0111111", "1111111");
    constant C_HALF : t_m7 := ("0000000", "0000001", "0000010", "0000100", "0001000", "0010000", "0100000", "1000000");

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

    -- K5 / K6 steps 0..6 = 2 / 3 / 4 / 5 / 6 / 8 / 16 levels, 7 = full.
    -- luma level k of N -> k x 1023 / (N-1)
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

    -- one speed at every frame rate: eighths of a 1080p30 frame per field
    function f_eighths(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 2 | 4 | 6 | 10 | 14 => return to_unsigned(4, 4);
            when 1 | 5 | 8 | 12          => return to_unsigned(5, 4);
            when 3 | 9 | 11              => return to_unsigned(10, 4);
            when others                  => return to_unsigned(8, 4);
        end case;
    end function;

    -- one round of the band hash (the add makes it non-linear)
    function f_mix(h : unsigned(23 downto 0)) return unsigned is
    begin
        return (h xor shift_left(h, 5)) + rotate_right(h, 9);
    end function;

    signal s_k_cell, s_k_rows, s_k_dith, s_k_rate, s_k_lbits, s_k_cbits : unsigned(9 downto 0);
    signal s_sw_tear, s_sw_snap, s_sw_slide, s_sw_mirror, s_sw_split : std_logic;
    signal s_p_shear : unsigned(9 downto 0);

    -- knob zones (live) and their per-field copies
    signal s_zcell : unsigned(2 downto 0) := to_unsigned(3, 3);
    signal s_zrows : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_zdith : unsigned(2 downto 0) := to_unsigned(1, 3);
    signal s_zl, s_zc : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_live : std_logic_vector(4 downto 0) := (others => '0');  -- cell, rows, dither, luma, chroma knob seen at a real position
    signal s_fcell, s_frows, s_fdith : unsigned(2 downto 0) := (others => '0');
    signal s_cmask, s_chalf, s_rmask : unsigned(6 downto 0) := (others => '0');
    signal s_mask11, s_half11 : unsigned(10 downto 0) := (others => '0');
    signal s_gp, s_gk : unsigned(13 downto 0) := (others => '0');     -- glided P12 / K4 (10.4)
    -- quantizer constants
    signal s_lstep : unsigned(10 downto 0) := to_unsigned(256, 11);                 -- 1024 / levels
    signal s_ld0, s_ld1, s_ld2, s_ld3 : signed(10 downto 0) := (others => '0');    -- luma dither, (2b-3)/8 step
    signal s_cd0, s_cd1, s_cd2, s_cd3 : unsigned(9 downto 0) := (others => '0');  -- chroma round + dither, /1024 of a step
    signal s_cqh : unsigned(9 downto 0) := (others => '0');                       -- chroma round, no dither

    -- frame-constant serial multiplier: P12^2 -> amplitude, K4^2 -> step
    signal s_mph : unsigned(1 downto 0) := (others => '0');
    signal s_mit : unsigned(3 downto 0) := (others => '0');
    signal s_mA  : unsigned(23 downto 0) := (others => '0');
    signal s_mB  : unsigned(11 downto 0) := (others => '0');
    signal s_mP  : unsigned(23 downto 0) := (others => '0');
    signal s_sq  : unsigned(11 downto 0) := (others => '0');
    signal s_range, s_floor : unsigned(10 downto 0) := (others => '0');
    signal s_amp  : unsigned(10 downto 0) := to_unsigned(30, 11);    -- shear amplitude, px
    signal s_step : unsigned(12 downto 0) := (others => '0');        -- zigzag step per line (16-bit phase)
    signal s_prob : unsigned(8 downto 0) := (others => '0');         -- tear share /256

    -- per-line shear sequencer (runs in hblank, from the avid fall)
    signal s_fph, s_tph : unsigned(15 downto 0) := (others => '0');
    signal s_spd  : unsigned(3 downto 0) := to_unsigned(8, 4);       -- eighths of a 1080p30 frame per field
    signal s_fdst : unsigned(10 downto 0) := to_unsigned(C_SPEED, 11);  -- zigzag roll per field
    signal s_vy   : unsigned(18 downto 0) := (others => '0');        -- virtual line of the next line, Q8
    signal s_tck  : unsigned(12 downto 0) := (others => '0');        -- tear clock, eighths; a band holds 32
    signal s_eps  : unsigned(12 downto 0) := (others => '0');
    signal s_h    : unsigned(23 downto 0) := (others => '0');        -- band hash
    signal s_ls   : unsigned(4 downto 0) := (others => '1');         -- 31 = idle
    signal s_w    : signed(10 downto 0) := (others => '0');
    signal s_wneg : std_logic := '0';
    signal s_lA, s_lP : unsigned(20 downto 0) := (others => '0');
    signal s_lB   : unsigned(9 downto 0) := (others => '0');
    signal s_offr, s_offs : signed(11 downto 0) := (others => '0');
    signal s_offn, s_offcn : signed(11 downto 0) := (others => '0');  -- next line
    signal s_offl, s_offcl : signed(11 downto 0) := (others => '0');  -- this line (luma / chroma)

    signal s_rx, s_wr_x : unsigned(10 downto 0) := (others => '0');
    signal s_in_y, s_in_u, s_in_v : unsigned(9 downto 0) := (others => '0');
    signal s_prev_hsync_n, s_prev_vsync_n, s_prev_avid : std_logic := '1';
    signal s_line : unsigned(10 downto 0) := (others => '0');
    signal s_line_width : unsigned(10 downto 0) := to_unsigned(720, 11);   -- virtual units
    -- resolution scaling: steps (free-running from the timing ID), virtual x
    -- counters, the edge inset in virtual units, the width that sizes the shear
    signal s_stx  : unsigned(2 downto 0) := to_unsigned(2, 3);        -- Q.1 per pixel
    signal s_sty  : unsigned(11 downto 0) := to_unsigned(256, 12);    -- Q4.8 per field line
    signal s_msd, s_m720 : std_logic := '0';
    signal s_vrx, s_vwx : unsigned(12 downto 0) := (others => '0');   -- Q.1
    signal s_cedge : unsigned(10 downto 0) := to_unsigned(C_EDGE, 11);
    signal s_ce13, s_nce13 : signed(12 downto 0) := to_signed(C_EDGE, 13);
    signal s_wsz  : unsigned(10 downto 0) := to_unsigned(1920, 11);
    signal s_ya   : unsigned(15 downto 0) := (others => '0');         -- line position in its cell row, Q8.8
    signal s_rowst : std_logic := '1';                                -- the line starts a cell row
    signal s_stepv : unsigned(15 downto 0) := (others => '0');        -- zigzag step per field line
    signal s_saw_active : std_logic := '0';
    -- rows: capture flag and banks of this line, bank of the last capture
    signal s_cap, s_wbank, s_rbank, s_lastcap, s_prevcap : std_logic := '0';
    -- hsync->avid parity of this line and of each bank's capture line
    signal s_hpar, s_cpar0, s_cpar1, s_swap, s_wswap : std_logic := '0';
    signal s_dline : unsigned(7 downto 0) := (others => '0');

    -- edge bounds (registered) so the compares run on the source value in
    -- parallel with the mirror negate / subtract
    signal s_w_edge : unsigned(10 downto 0) := to_unsigned(200, 11);   -- line_width - 1 - C_EDGE
    signal s_w2m1, s_we13, s_wl13, s_nwe13, s_rce13, s_rwe13 : signed(12 downto 0) := (others => '0');

    -- x by stage (s_xs(k) = x of the stage-k pixel; stage 1 is s_wr_x)
    type t_x is array (2 to 11) of unsigned(10 downto 0);
    signal s_xs : t_x := (others => (others => '0'));
    signal s_a2, s_c2 : signed(12 downto 0) := (others => '0');
    signal s_e3, s_ec3, s_h4, s_hc4 : unsigned(10 downto 0) := (others => '0');
    signal s_vY5, s_vC5, s_vY6, s_vC6, s_vY7, s_vC7, s_vY8, s_vC8 : unsigned(10 downto 0) := (others => '0');
    signal s_pY6, s_pC6 : unsigned(11 downto 0) := (others => '0');   -- V + 1
    signal s_tY7, s_tC7 : unsigned(13 downto 0) := (others => '0');   -- x 5
    signal s_tY8, s_tC8 : unsigned(17 downto 0) := (others => '0');   -- x 17
    signal s_addrY, s_addrC : unsigned(10 downto 0) := (others => '0');
    signal s_raY0, s_raY1, s_raC0, s_raC1 : unsigned(10 downto 0) := (others => '0');   -- per bank
    type t_cb is array (5 to 11) of std_logic;
    signal s_cb : t_cb := (others => '0');
    -- fetch + posterize
    signal s_y7 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u7, s_v7 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_db7, s_db8, s_db9, s_db10, s_db11 : unsigned(1 downto 0) := (others => '0');
    signal s_don7, s_don8, s_don9, s_don10, s_don11 : std_logic := '0';
    signal s_a8 : unsigned(9 downto 0) := (others => '0');
    signal s_n19 : unsigned(10 downto 0) := (others => '0');
    signal s_n29 : unsigned(6 downto 0) := (others => '0');
    signal s_yn10, s_t11, s_t12, s_rep13, s_d114 : unsigned(9 downto 0) := (others => '0');
    signal s_p12 : unsigned(13 downto 0) := (others => '0');
    signal s_d214 : unsigned(4 downto 0) := (others => '0');
    signal s_yq15 : unsigned(9 downto 0) := to_unsigned(64, 10);
    -- chroma, the same for U (0) and V (1): sign and strength about 512
    type t_c10 is array (0 to 1) of unsigned(9 downto 0);
    type t_c12 is array (0 to 1) of unsigned(11 downto 0);
    type t_c14 is array (0 to 1) of unsigned(13 downto 0);
    type t_c4 is array (0 to 1) of unsigned(3 downto 0);
    type t_c9 is array (0 to 1) of unsigned(8 downto 0);
    type t_neg is array (8 to 13) of std_logic_vector(1 downto 0);
    type t_m is array (9 to 12) of t_c9;
    signal s_neg : t_neg := (others => "00");
    signal s_m8, s_mn10, s_cq14, s_cq15 : t_c10 := (others => (others => '0'));
    signal s_mn9 : t_c12 := (others => (others => '0'));
    signal s_mp11 : t_c14 := (others => (others => '0'));
    signal s_ck12 : t_c4 := (others => (others => '0'));
    signal s_mk13 : t_c9 := (others => (others => '0'));
    signal s_md : t_m := (others => (others => (others => '0')));

    -- cell averaging (write side; w<n> = n clocks after data_in)
    signal s_kb   : unsigned(2 downto 0) := (others => '0');          -- log2 of the box, pixels
    signal s_bmask, s_boff : unsigned(6 downto 0) := (others => '0'); -- box - 1, (box - 1) / 2
    signal s_wlast : unsigned(10 downto 0) := to_unsigned(1907, 11);  -- last pixel inside the inset
    signal s_a0   : unsigned(10 downto 0) := (others => '0');         -- column of the first mean
    signal s_first, s_second : std_logic := '0';                      -- line 1 / 2 of the cell row
    signal s_y2, s_y3, s_y4, s_y5 : unsigned(9 downto 0) := (others => '0');
    signal s_u2, s_v2, s_u3, s_v3, s_u4, s_v4, s_u5, s_v5 : unsigned(7 downto 0) := x"80";
    signal s_x2   : unsigned(7 downto 0) := (others => '0');
    signal s_age2 : unsigned(7 downto 0) := (others => '0');
    signal s_go2, s_go3, s_go4, s_go5, s_go6, s_go7, s_go8, s_go9 : std_logic := '0';
    signal s_erl3, s_erl4, s_erl5 : std_logic := '0';
    type t_ring is array (0 to 255) of std_logic_vector(15 downto 0);
    signal r_dlA, r_dlB : t_ring := (others => (others => '0'));
    signal s_dA4, s_dB4 : std_logic_vector(15 downto 0) := (others => '0');
    attribute no_rw_check of r_dlA : signal is true;
    attribute no_rw_check of r_dlB : signal is true;
    signal s_ra3  : unsigned(7 downto 0) := (others => '0');
    signal s_oy5, s_fy : unsigned(9 downto 0) := (others => '0');
    signal s_ou5, s_ov5, s_fu, s_fv : unsigned(7 downto 0) := x"80";
    signal s_dy6 : signed(10 downto 0) := (others => '0');
    signal s_du6, s_dv6 : signed(8 downto 0) := (others => '0');
    signal s_iy7 : signed(17 downto 0) := (others => '0');
    signal s_iu7, s_iv7 : signed(15 downto 0) := (others => '0');
    signal s_sy8 : unsigned(16 downto 0) := (others => '0');          -- mean x 128
    signal s_su8, s_sv8 : unsigned(14 downto 0) := (others => '0');
    signal s_c5, s_c10 : unsigned(10 downto 0) := (others => '0');    -- read / write column
    signal s_run5, s_run6, s_run7, s_run8, s_run9, s_run10 : std_logic := '0';
    signal s_ob8y, s_m9y, s_o9y, s_n10y : unsigned(9 downto 0) := (others => '0');
    signal s_ob8u, s_ob8v, s_m9u, s_m9v, s_o9u, s_o9v, s_n10u, s_n10v : unsigned(7 downto 0) := x"80";
    signal s_e9y : signed(10 downto 0) := (others => '0');
    signal s_e9u, s_e9v : signed(8 downto 0) := (others => '0');

    -- output conditioning: [1 2 1] window, g1 the centre
    signal s_y15, s_g1y, s_g2y, s_y17, s_y18 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u15, s_v15, s_g1u, s_g2u, s_g1v, s_g2v : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_u17, s_v17, s_u18, s_v18 : unsigned(9 downto 0) := to_unsigned(512, 10);

    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_hsync_sr : t_bit_shift := (others => '1');
    signal s_vsync_sr : t_bit_shift := (others => '1');
    signal s_field_sr : t_bit_shift := (others => '1');
    signal s_avid_sr  : t_bit_shift := (others => '0');               -- s_avid_sr(k) = avid of the stage-(k+1) pixel

    -- old + (new - old) x 1/2 or 1/4, rounded
    function f_blend(o : unsigned; e : signed; half : std_logic) return unsigned is
        variable q : signed(e'length downto 0);
        variable w : signed(e'length downto 0);
    begin
        if half = '1' then q := resize(e, q'length);
        else q := resize(shift_right(e, 1), q'length); end if;
        w := signed(resize(o & '1', w'length)) + q;
        return unsigned(w(o'length downto 1));
    end function;

begin

    s_k_cell  <= unsigned(registers_in(0));
    s_k_rows  <= unsigned(registers_in(1));
    s_k_dith  <= unsigned(registers_in(2));
    s_k_rate  <= unsigned(registers_in(3));
    s_k_lbits <= unsigned(registers_in(4));
    s_k_cbits <= unsigned(registers_in(5));
    s_sw_tear   <= registers_in(6)(0);
    s_sw_snap   <= registers_in(6)(1);
    s_sw_slide  <= registers_in(6)(2);
    s_sw_mirror <= registers_in(6)(3);
    s_sw_split  <= registers_in(6)(4);
    s_p_shear <= unsigned(registers_in(7));

    p_ctrl : process(clk)
        variable v_tg, v_cur, v_dg : signed(14 downto 0);
        variable v_s8 : unsigned(10 downto 0);
        variable v_f  : unsigned(15 downto 0);
        variable v_ph : unsigned(10 downto 0);
        variable v_t  : unsigned(9 downto 0);
        variable v_o  : signed(11 downto 0);
        variable v_cap : std_logic;
        variable v_kb, v_ep : unsigned(2 downto 0);
        variable v_nw : signed(10 downto 0);
        variable v_ya : unsigned(16 downto 0);
    begin
        if rising_edge(clk) then
            s_in_y <= unsigned(data_in.y); s_in_u <= unsigned(data_in.u); s_in_v <= unsigned(data_in.v);
            s_prev_hsync_n <= data_in.hsync_n; s_prev_vsync_n <= data_in.vsync_n; s_prev_avid <= data_in.avid;
            -- resolution scaling: per-mode steps, free-running
            s_stx <= f_vstep_x(registers_in(8)(3 downto 0));
            s_sty <= f_vstep_y(registers_in(8)(3 downto 0));
            case to_integer(unsigned(registers_in(8)(3 downto 0))) is
                when 0 | 4 | 8 | 12 => s_msd <= '1'; s_m720 <= '0'; s_cedge <= to_unsigned(2 * C_EDGE, 11);
                when 5 | 6 | 14     => s_msd <= '0'; s_m720 <= '1'; s_cedge <= to_unsigned(C_EDGE + C_EDGE / 2, 11);
                when others         => s_msd <= '0'; s_m720 <= '0'; s_cedge <= to_unsigned(C_EDGE, 11);
            end case;
            s_ce13  <= signed(resize(s_cedge, 13));
            s_nce13 <= -signed(resize(s_cedge, 13));
            if s_msd = '1' then s_wsz <= to_unsigned(1920, 11); else s_wsz <= s_line_width; end if;
            if data_in.avid = '1' then
                s_rx <= s_rx + 1; s_vrx <= s_vrx + s_stx; s_saw_active <= '1';
            else
                s_rx <= (others => '0'); s_vrx <= (others => '0');
            end if;
            if s_avid_sr(0) = '1' then
                s_wr_x <= s_wr_x + 1; s_vwx <= s_vwx + s_stx;
            else
                s_wr_x <= (others => '0'); s_vwx <= (others => '0');
            end if;
            -- knob zones
            if s_k_cell >= 8 then s_live(0) <= '1'; end if;
            if s_k_rows >= 8 then s_live(1) <= '1'; end if;
            if s_k_dith >= 8 then s_live(2) <= '1'; end if;
            if s_k_lbits >= 8 then s_live(3) <= '1'; end if;
            if s_k_cbits >= 8 then s_live(4) <= '1'; end if;
            s_zcell <= f_zone(s_k_cell, s_zcell, s_live(0));
            s_zrows <= f_zone(s_k_rows, s_zrows, s_live(1));
            s_zdith <= f_zone(s_k_dith, s_zdith, s_live(2));
            s_zl    <= f_zone(s_k_lbits, s_zl, s_live(3));
            s_zc    <= f_zone(s_k_cbits, s_zc, s_live(4));
            -- per-field cell constants
            s_cmask <= C_MASK(to_integer(s_fcell));
            s_chalf <= C_HALF(to_integer(s_fcell));
            s_rmask <= C_MASK(to_integer(s_frows));
            s_mask11 <= resize(s_cmask, 11);
            s_half11 <= resize(s_chalf, 11);
            -- averaging box: the cell's width in pixels (720p: 3/4 of it)
            if s_msd = '1' or s_m720 = '1' then
                if s_fcell = 0 then v_kb := (others => '0'); else v_kb := s_fcell - 1; end if;
            else
                v_kb := s_fcell;
            end if;
            s_kb <= v_kb;
            s_bmask <= C_MASK(to_integer(s_kb));
            s_boff  <= '0' & s_bmask(6 downto 1);
            s_a0    <= to_unsigned(C_EDGE, 11) - resize(s_boff, 11);
            -- quantizer constants
            case to_integer(s_zl) is
                when 0 => s_lstep <= to_unsigned(512, 11);
                when 1 => s_lstep <= to_unsigned(341, 11);
                when 2 => s_lstep <= to_unsigned(256, 11);
                when 3 => s_lstep <= to_unsigned(205, 11);
                when 4 => s_lstep <= to_unsigned(171, 11);
                when 5 => s_lstep <= to_unsigned(128, 11);
                when 6 => s_lstep <= to_unsigned(64, 11);
                when others => s_lstep <= to_unsigned(4, 11);
            end case;
            v_s8 := shift_right(s_lstep, 3);
            s_ld0 <= -signed(shift_right(s_lstep, 2) + v_s8); s_ld1 <= -signed(v_s8);
            s_ld2 <= signed(v_s8); s_ld3 <= signed(shift_right(s_lstep, 2) + v_s8);
            -- chroma rounding: a strength goes up to the next level at 1/2 of a
            -- step; on the two lowest settings already at ~40 codes from grey
            case to_integer(s_zc) is
                when 0 =>
                    s_cd0 <= to_unsigned(896, 10); s_cd1 <= to_unsigned(921, 10);
                    s_cd2 <= to_unsigned(944, 10); s_cd3 <= to_unsigned(969, 10); s_cqh <= to_unsigned(933, 10);
                when 1 =>
                    s_cd0 <= to_unsigned(768, 10); s_cd1 <= to_unsigned(818, 10);
                    s_cd2 <= to_unsigned(864, 10); s_cd3 <= to_unsigned(914, 10); s_cqh <= to_unsigned(842, 10);
                when others =>
                    s_cd0 <= to_unsigned(128, 10); s_cd1 <= to_unsigned(384, 10);
                    s_cd2 <= to_unsigned(640, 10); s_cd3 <= to_unsigned(896, 10); s_cqh <= to_unsigned(512, 10);
            end case;
            -- one speed at every frame rate
            s_spd  <= f_eighths(registers_in(8)(3 downto 0));
            s_fdst <= shift_left(resize(s_spd, 11), 6) + shift_left(resize(s_spd, 11), 5);     -- 768 x eighths / 8
            -- tear share: 1/8 of the bands at 0, all of them at the top, straight
            s_prob <= to_unsigned(32, 9) + resize(s_gk(13 downto 6), 9) - resize(s_gk(13 downto 9), 9);
            -- shear range: width/64 .. width/2 (of 1920 units on the 4:3 SD window)
            s_floor <= resize(s_wsz(10 downto 6), 11);
            s_range <= resize(s_wsz(10 downto 1), 11) - resize(s_wsz(10 downto 6), 11);
            -- edge bounds
            s_w2m1 <= signed(resize(s_line_width & '0', 13)) - 1;
            s_w_edge <= s_line_width - s_cedge - 1;
            s_we13  <= signed(resize(s_w_edge, 13));
            s_wl13  <= signed(resize(s_line_width, 13));
            s_nwe13 <= -signed(resize(s_w_edge, 13));
            s_rce13 <= s_w2m1 - s_ce13;
            s_rwe13 <= signed(resize(s_line_width, 13)) + s_ce13;

            -- per-line shear: wave (or tear) x amplitude, one op per state
            case to_integer(s_ls) is
                -- tear bands: groups of 64 virtual lines jump together, each group
                -- in its own time; a hash of group and epoch cuts the group into
                -- bands of 64, 32 or 16 lines and gives every band its tear
                when 0 =>
                    v_ep := (s_vy(14) & s_vy(15) & s_vy(16)) xor ('0' & s_vy(18 downto 17));
                    s_eps <= s_tck + resize(v_ep & "00", 13);
                    s_ls <= s_ls + 1;
                when 1 =>
                    s_h <= x"5A3C96" xor (s_eps(12 downto 5) & "00" & s_vy(18 downto 14) & "0000" & "00000");
                    s_ls <= s_ls + 1;
                when 2 | 3 | 4 | 6 | 7 | 8 =>
                    s_h <= f_mix(s_h);
                    s_ls <= s_ls + 1;
                when 5 =>
                    if s_h(21) = '1' then                      -- 16 lines
                        s_h(8 downto 7) <= s_h(8 downto 7) xor s_vy(13 downto 12);
                        s_h(16 downto 15) <= s_h(16 downto 15) xor s_vy(13 downto 12);
                    elsif s_h(20) = '1' then                   -- 32 lines
                        s_h(8) <= s_h(8) xor s_vy(13); s_h(16) <= s_h(16) xor s_vy(13);
                    end if;
                    s_ls <= s_ls + 1;
                when 9 =>
                    if s_sw_tear = '1' then
                        if resize(s_h(23 downto 16), 9) < s_prob then
                            -- 1/2 .. all of the amount, either way: every tear shows
                            s_w(10 downto 8) <= signed'(s_h(9) & s_h(9) & not s_h(9)); s_w(7 downto 0) <= signed(s_h(7 downto 0));
                        else
                            s_w <= (others => '0');
                        end if;
                    else
                        v_ph := s_tph(15 downto 5);
                        if v_ph(10) = '1' then v_t := not v_ph(9 downto 0); else v_t := v_ph(9 downto 0); end if;
                        s_w <= signed('0' & v_t) - 512;
                    end if;
                    s_ls <= s_ls + 1;
                when 10 =>
                    s_wneg <= s_w(10);
                    v_nw := -s_w;
                    if s_w(10) = '1' then s_lB <= unsigned(v_nw(9 downto 0));
                    else s_lB <= unsigned(s_w(9 downto 0)); end if;
                    s_lA <= resize(s_amp, 21);
                    s_lP <= (others => '0');
                    s_ls <= s_ls + 1;
                when 11 to 20 =>
                    if s_lB(0) = '1' then s_lP <= s_lP + s_lA; end if;
                    s_lA <= shift_left(s_lA, 1);
                    s_lB <= shift_right(s_lB, 1);
                    s_ls <= s_ls + 1;
                when 21 =>
                    v_o := signed(s_lP(20 downto 9));
                    if s_wneg = '1' then s_offr <= -v_o; else s_offr <= v_o; end if;
                    s_ls <= s_ls + 1;
                when 22 =>
                    -- Cells: round to the nearest whole cell
                    if s_sw_snap = '1' then
                        s_offs <= signed(unsigned(s_offr + signed(resize(s_chalf, 12))) and not resize(s_cmask, 12));
                    else
                        s_offs <= s_offr;
                    end if;
                    s_ls <= s_ls + 1;
                when 23 =>
                    s_offn <= s_offs;
                    if s_sw_split = '1' then s_offcn <= -s_offs; else s_offcn <= s_offs; end if;
                    s_ls <= s_ls + 1;
                when others => null;
            end case;

            -- line start: banks, capture, parity swap, offsets, dither row
            s_hpar <= not s_hpar;
            if s_prev_avid = '0' and data_in.avid = '1' then
                v_cap := s_rowst;                     -- the line starts a cell row
                s_cap   <= v_cap;
                s_rbank <= s_lastcap;                 -- the last completed capture
                s_wbank <= not s_lastcap;
                if s_lastcap = '1' then s_swap <= s_hpar xor s_cpar1; else s_swap <= s_hpar xor s_cpar0; end if;
                -- a cell row's first line loads its bank and sets its parity; U/V
                -- of its other lines are swapped to that parity on the way in
                s_first <= s_prevcap; s_second <= s_first;
                if s_prevcap = '1' then
                    if s_lastcap = '1' then s_cpar0 <= s_hpar; else s_cpar1 <= s_hpar; end if;
                    s_wswap <= '0';
                elsif s_lastcap = '1' then s_wswap <= s_hpar xor s_cpar0;
                else s_wswap <= s_hpar xor s_cpar1; end if;
                -- Slide: a new offset only where a new cell row starts
                if s_sw_slide = '0' or s_prevcap = '1' then
                    s_offl <= s_offn; s_offcl <= s_offcn;
                end if;
                s_dline <= s_line(7 downto 0);
            end if;
            -- line end: next line's phase, start its shear
            if s_prev_avid = '1' and data_in.avid = '0' then
                s_line_width <= s_vrx(11 downto 1); s_line <= s_line + 1;
                s_wlast <= s_rx - (C_EDGE + 1);
                s_vy <= s_vy + s_sty;
                -- cell rows in virtual lines (Q8; 2^rows units, so the wrap is a mask)
                v_ya := resize(s_ya, 17) + s_sty;
                s_ya <= (v_ya(15 downto 8) and ('0' & s_rmask)) & v_ya(7 downto 0);
                if (v_ya(16 downto 8) and not ("00" & s_rmask)) /= 0 then s_rowst <= '1'; else s_rowst <= '0'; end if;
                if s_cap = '1' then s_lastcap <= s_wbank; end if;
                s_prevcap <= s_cap;
                s_tph <= s_tph + s_stepv;
                s_ls <= (others => '0');
            end if;
            if data_in.hsync_n = '0' and s_prev_hsync_n = '1' then
                s_hpar <= '0';
            end if;
            -- frame start (idempotent: vsync may serrate): line 0 captures
            -- into bank 0 and starts a cell row; the field's own phase
            if data_in.vsync_n = '0' and s_prev_vsync_n = '1' then
                s_line <= (others => '0'); s_vy <= (others => '0');
                s_ya <= (others => '0'); s_rowst <= '1';
                s_lastcap <= '1'; s_prevcap <= '1';
                v_f := s_fph;
                if s_saw_active = '1' then
                    v_f := s_fph + s_fdst;
                    s_tck <= s_tck + s_spd;
                    -- glide P12 by 1/4 and K4 by 1/8 of the gap per field
                    v_tg := signed(resize(unsigned'(s_p_shear & "0000"), 15)); v_cur := signed(resize(s_gp, 15));
                    v_dg := v_tg - v_cur;
                    v_cur := v_cur + shift_right(v_dg, 2);
                    s_gp <= unsigned(v_cur(13 downto 0));
                    v_tg := signed(resize(unsigned'(s_k_rate & "0000"), 15)); v_cur := signed(resize(s_gk, 15));
                    v_dg := v_tg - v_cur;
                    v_cur := v_cur + shift_right(v_dg, 3);
                    s_gk <= unsigned(v_cur(13 downto 0));
                    s_fcell <= s_zcell; s_frows <= s_zrows; s_fdith <= s_zdith;
                end if;
                s_fph <= v_f; s_tph <= v_f;
                s_ls <= (others => '0');
                s_saw_active <= '0';
            end if;

            s_hsync_sr(0) <= data_in.hsync_n; s_vsync_sr(0) <= data_in.vsync_n;
            s_field_sr(0) <= data_in.field_n; s_avid_sr(0)  <= data_in.avid;
            for i in 1 to C_LAT - 1 loop
                s_hsync_sr(i) <= s_hsync_sr(i - 1); s_vsync_sr(i) <= s_vsync_sr(i - 1);
                s_field_sr(i) <= s_field_sr(i - 1); s_avid_sr(i)  <= s_avid_sr(i - 1);
            end loop;
        end if;
    end process p_ctrl;

    -- frame constants, free-running: sq = P12^2, amp = floor + range*sq,
    -- step = K4^2 (the inputs only move at vsync)
    p_fmul : process(clk)
    begin
        if rising_edge(clk) then
            if s_mit = 0 then
                case to_integer(s_mph) is
                    when 0 => s_mA <= resize(s_gp(13 downto 2), 24); s_mB <= s_gp(13 downto 2);
                    when 1 => s_mA <= resize(s_range, 24);           s_mB <= s_sq;
                    when 2 => s_mA <= resize(s_gk(13 downto 2), 24); s_mB <= s_gk(13 downto 2);
                    when others => s_mA <= resize(s_step, 24);       s_mB <= s_sty;
                end case;
                s_mP <= (others => '0');
                s_mit <= s_mit + 1;
            elsif s_mit <= 12 then
                if s_mB(0) = '1' then s_mP <= s_mP + s_mA; end if;
                s_mA <= shift_left(s_mA, 1);
                s_mB <= shift_right(s_mB, 1);
                s_mit <= s_mit + 1;
            else
                case to_integer(s_mph) is
                    when 0 => s_sq <= s_mP(23 downto 12); s_mph <= "01";
                    when 1 => s_amp <= s_floor + s_mP(22 downto 12); s_mph <= "10";
                    when 2 => s_step <= s_mP(23 downto 11); s_mph <= "11";
                    -- zigzag step per field line: step x (1080 / active lines)
                    when others => s_stepv <= s_mP(23 downto 8); s_mph <= "00";
                end case;
                s_mit <= (others => '0');
            end if;
        end if;
    end process p_fmul;

    -- read address: 2 x + shear, 3 edge fill / mirror, 4 cell centre, 5 inset
    -- clamp (all virtual), 6..9 to a pixel
    p_addr : process(clk)
        variable v_cy, v_cc : unsigned(18 downto 0);
        procedure edge(signal src : in signed(12 downto 0); signal addr : out unsigned(10 downto 0)) is
            variable n, r : signed(12 downto 0);
        begin
            n := -src; r := s_w2m1 - src;
            if s_sw_mirror = '1' and src < 0 then
                if src > s_nce13 then addr <= s_cedge;
                elsif src < s_nwe13 then addr <= s_w_edge;
                else addr <= unsigned(n(10 downto 0)); end if;
            elsif s_sw_mirror = '1' and src >= s_wl13 then
                if src > s_rce13 then addr <= s_cedge;
                elsif src < s_rwe13 then addr <= s_w_edge;
                else addr <= unsigned(r(10 downto 0)); end if;
            elsif src < s_ce13 then addr <= s_cedge;
            elsif src > s_we13 then addr <= s_w_edge;
            else addr <= unsigned(src(10 downto 0)); end if;
        end procedure;
        procedure inset(signal h : in unsigned(10 downto 0); signal addr : out unsigned(10 downto 0)) is
        begin
            if h < s_cedge then addr <= s_cedge;
            elsif h > s_w_edge then addr <= s_w_edge;
            else addr <= h; end if;
        end procedure;
    begin
        if rising_edge(clk) then
            s_xs(2) <= s_wr_x;
            for i in 3 to 11 loop s_xs(i) <= s_xs(i - 1); end loop;
            -- 2 (virtual x)
            s_a2 <= signed(resize(s_vwx(11 downto 1), 13)) + resize(s_offl, 13);
            s_c2 <= signed(resize(s_vwx(11 downto 1), 13)) + resize(s_offcl, 13);
            -- 3
            edge(s_a2, s_e3);
            edge(s_c2, s_ec3);
            -- 4: hold to the centre of the cell
            s_h4  <= (s_e3 and not s_mask11) or s_half11;
            s_hc4 <= (s_ec3 and not s_mask11) or s_half11;
            -- 5
            inset(s_h4, s_vY5);
            inset(s_hc4, s_vC5);
            s_cb(5) <= s_h4(to_integer(s_fcell));     -- cell-index parity (Cell dither)
            for i in 6 to 11 loop s_cb(i) <= s_cb(i - 1); end loop;
            -- 6..9: virtual x -> line-buffer pixel (the one under the unit's
            -- centre): 1080 V, SD V/2, 720p floor((2V+1)/3) =
            -- ((V+1) x 21845) >> 15, as x5, x17, x257
            s_pY6 <= resize(s_vY5, 12) + 1;                 s_pC6 <= resize(s_vC5, 12) + 1;
            s_vY6 <= s_vY5;                                 s_vC6 <= s_vC5;
            s_tY7 <= resize(s_pY6, 14) + shift_left(resize(s_pY6, 14), 2);
            s_tC7 <= resize(s_pC6, 14) + shift_left(resize(s_pC6, 14), 2);
            s_vY7 <= s_vY6;                                 s_vC7 <= s_vC6;
            s_tY8 <= resize(s_tY7, 18) + shift_left(resize(s_tY7, 18), 4);
            s_tC8 <= resize(s_tC7, 18) + shift_left(resize(s_tC7, 18), 4);
            s_vY8 <= s_vY7;                                 s_vC8 <= s_vC7;
            if s_m720 = '1' then
                v_cy := resize(s_tY8, 19) + resize(s_tY8(17 downto 8), 19);
                v_cc := resize(s_tC8, 19) + resize(s_tC8(17 downto 8), 19);
                s_addrY <= v_cy(17 downto 7); s_addrC <= v_cc(17 downto 7);
            elsif s_msd = '1' then
                s_addrY <= '0' & s_vY8(10 downto 1); s_addrC <= '0' & s_vC8(10 downto 1);
            else
                s_addrY <= s_vY8; s_addrC <= s_vC8;
            end if;
            -- 10: the shown bank takes the picture's address, the other one the
            -- averaging's
            if s_rbank = '0' then
                s_raY0 <= s_addrY; s_raC0 <= s_addrC; s_raY1 <= s_c5; s_raC1 <= s_c5;
            else
                s_raY1 <= s_addrY; s_raC1 <= s_addrC; s_raY0 <= s_c5; s_raC0 <= s_c5;
            end if;
        end if;
    end process p_addr;

    -- cell averaging: a running sum of 2^k pixels along the line, x 128 / box
    -- so that its top bits are the mean; loaded afresh from the first pixel
    -- inside the inset on every line.  The mean is centred by writing it
    -- (box - 1) / 2 columns back, and blended into the bank of the cell row in
    -- progress.  Past the last pixel inside the inset the input holds, and the
    -- last means are written in hblank (up to 75 clocks).
    p_avg : process(clk)
        variable v_oy : unsigned(9 downto 0);
        variable v_ou, v_ov : unsigned(7 downto 0);
        variable v_n : integer range 0 to 7;
    begin
        if rising_edge(clk) then
            -- 2: the inset; U/V to the parity of the cell row's first line
            s_go2 <= '0';
            if s_avid_sr(0) = '1' and s_wr_x >= C_EDGE and s_wr_x <= s_wlast then
                s_y2 <= s_in_y;
                if s_wswap = '1' then s_u2 <= s_in_v(9 downto 2); s_v2 <= s_in_u(9 downto 2);
                else s_u2 <= s_in_u(9 downto 2); s_v2 <= s_in_v(9 downto 2); end if;
                if s_wr_x = C_EDGE then s_go2 <= '1'; end if;
            end if;
            s_x2 <= s_x2 + 1;
            if s_avid_sr(0) = '1' and s_wr_x = C_EDGE then s_age2 <= (others => '0');
            elsif s_age2 /= 255 then s_age2 <= s_age2 + 1; end if;
            -- 3: ring write (p_ring); the read column, one box back
            s_ra3 <= s_x2 - resize(s_bmask, 8) - 1;
            if (s_age2 and not resize(s_bmask, 8)) = 0 then s_erl3 <= '1'; else s_erl3 <= '0'; end if;
            s_erl4 <= s_erl3; s_erl5 <= s_erl4;
            s_y3 <= s_y2; s_y4 <= s_y3; s_y5 <= s_y4;
            s_u3 <= s_u2; s_u4 <= s_u3; s_u5 <= s_u4;
            s_v3 <= s_v2; s_v4 <= s_v3; s_v5 <= s_v4;
            s_go3 <= s_go2; s_go4 <= s_go3; s_go5 <= s_go4; s_go6 <= s_go5; s_go7 <= s_go6; s_go8 <= s_go7; s_go9 <= s_go8;
            -- 5: the pixel that leaves the box (ring read at 4)
            s_oy5 <= unsigned(s_dA4(15 downto 6));
            s_ou5 <= unsigned(s_dB4(15 downto 8)); s_ov5 <= unsigned(s_dB4(7 downto 0));
            -- 6: difference; before the box is full the first pixel leaves
            if s_go5 = '1' then s_fy <= s_y5; s_fu <= s_u5; s_fv <= s_v5; end if;
            if s_erl5 = '1' then v_oy := s_fy; v_ou := s_fu; v_ov := s_fv;
            else v_oy := s_oy5; v_ou := s_ou5; v_ov := s_ov5; end if;
            s_dy6 <= signed(resize(s_y5, 11)) - signed(resize(v_oy, 11));
            s_du6 <= signed(resize(s_u5, 9)) - signed(resize(v_ou, 9));
            s_dv6 <= signed(resize(s_v5, 9)) - signed(resize(v_ov, 9));
            -- 7: x 128 / box
            v_n := to_integer(s_kb);
            s_iy7 <= shift_right(signed(s_dy6 & "0000000"), v_n);
            s_iu7 <= shift_right(signed(s_du6 & "0000000"), v_n);
            s_iv7 <= shift_right(signed(s_dv6 & "0000000"), v_n);
            -- 8: the running sum
            if s_go7 = '1' then
                s_sy8 <= s_fy & "0000000"; s_su8 <= s_fu & "0000000"; s_sv8 <= s_fv & "0000000";
            else
                s_sy8 <= s_sy8 + unsigned(s_iy7(16 downto 0));
                s_su8 <= s_su8 + unsigned(s_iu7(14 downto 0));
                s_sv8 <= s_sv8 + unsigned(s_iv7(14 downto 0));
            end if;
            -- read column (5; bank address 6, data 7, fabric 8) and write column (10)
            if s_go4 = '1' then s_c5 <= s_a0; else s_c5 <= s_c5 + 1; end if;
            if s_go4 = '1' then s_run5 <= '1'; elsif s_c5 = s_wlast then s_run5 <= '0'; end if;
            s_run6 <= s_run5; s_run7 <= s_run6; s_run8 <= s_run7; s_run9 <= s_run8; s_run10 <= s_run9;
            if s_go9 = '1' then s_c10 <= s_a0; else s_c10 <= s_c10 + 1; end if;
            if s_rbank = '1' then
                s_ob8y <= unsigned(s_rdY0); s_ob8u <= unsigned(s_rdU0); s_ob8v <= unsigned(s_rdV0);
            else
                s_ob8y <= unsigned(s_rdY1); s_ob8u <= unsigned(s_rdU1); s_ob8v <= unsigned(s_rdV1);
            end if;
            -- 9: new mean against the bank
            s_m9y <= s_sy8(16 downto 7); s_m9u <= s_su8(14 downto 7); s_m9v <= s_sv8(14 downto 7);
            s_o9y <= s_ob8y; s_o9u <= s_ob8u; s_o9v <= s_ob8v;
            s_e9y <= signed(resize(s_sy8(16 downto 7), 11)) - signed(resize(s_ob8y, 11));
            s_e9u <= signed(resize(s_su8(14 downto 7), 9)) - signed(resize(s_ob8u, 9));
            s_e9v <= signed(resize(s_sv8(14 downto 7), 9)) - signed(resize(s_ob8v, 9));
            -- 10: load (first line of the row), 1/2 (second) or 1/4
            if s_first = '1' then
                s_n10y <= s_m9y; s_n10u <= s_m9u; s_n10v <= s_m9v;
            else
                s_n10y <= f_blend(s_o9y, s_e9y, s_second);
                s_n10u <= f_blend(s_o9u, s_e9u, s_second);
                s_n10v <= f_blend(s_o9v, s_e9v, s_second);
            end if;
        end if;
    end process p_avg;

    p_ringA : process(clk)
    begin
        if rising_edge(clk) then
            s_dA4 <= r_dlA(to_integer(s_ra3));
            r_dlA(to_integer(s_x2)) <= std_logic_vector(s_y2) & "000000";
        end if;
    end process;
    p_ringB : process(clk)
    begin
        if rising_edge(clk) then
            s_dB4 <= r_dlB(to_integer(s_ra3));
            r_dlB(to_integer(s_x2)) <= std_logic_vector(s_u2) & std_logic_vector(s_v2);
        end if;
    end process;

    -- line buffers: the bank in progress written at 10, both read at 10
    p_lbY0 : process(clk)
    begin
        if rising_edge(clk) then
            s_rdY0 <= lbY0(to_integer(s_raY0));
            if s_run10 = '1' and s_wbank = '0' then lbY0(to_integer(s_c10)) <= std_logic_vector(s_n10y); end if;
        end if;
    end process;
    p_lbY1 : process(clk)
    begin
        if rising_edge(clk) then
            s_rdY1 <= lbY1(to_integer(s_raY1));
            if s_run10 = '1' and s_wbank = '1' then lbY1(to_integer(s_c10)) <= std_logic_vector(s_n10y); end if;
        end if;
    end process;
    p_lbU0 : process(clk)
    begin
        if rising_edge(clk) then
            s_rdU0 <= lbU0(to_integer(s_raC0(10 downto 1)));
            if s_run10 = '1' and s_wbank = '0' and s_c10(0) = '1' then lbU0(to_integer(s_c10(10 downto 1))) <= std_logic_vector(s_n10u); end if;
        end if;
    end process;
    p_lbU1 : process(clk)
    begin
        if rising_edge(clk) then
            s_rdU1 <= lbU1(to_integer(s_raC1(10 downto 1)));
            if s_run10 = '1' and s_wbank = '1' and s_c10(0) = '1' then lbU1(to_integer(s_c10(10 downto 1))) <= std_logic_vector(s_n10u); end if;
        end if;
    end process;
    p_lbV0 : process(clk)
    begin
        if rising_edge(clk) then
            s_rdV0 <= lbV0(to_integer(s_raC0(10 downto 1)));
            if s_run10 = '1' and s_wbank = '0' and s_c10(0) = '1' then lbV0(to_integer(s_c10(10 downto 1))) <= std_logic_vector(s_n10v); end if;
        end if;
    end process;
    p_lbV1 : process(clk)
    begin
        if rising_edge(clk) then
            s_rdV1 <= lbV1(to_integer(s_raC1(10 downto 1)));
            if s_run10 = '1' and s_wbank = '1' and s_c10(0) = '1' then lbV1(to_integer(s_c10(10 downto 1))) <= std_logic_vector(s_n10v); end if;
        end if;
    end process;

    p_pix : process(clk)
        variable v_y, v_u, v_v : unsigned(9 downto 0);
        variable v_xb, v_yb : std_logic;
        variable v_j  : integer range 0 to 7;
        variable v_dc : unsigned(9 downto 0);
        variable v_q  : unsigned(13 downto 0);
        variable v_c  : unsigned(9 downto 0);
        variable v_n  : unsigned(10 downto 0);
        variable v_t  : signed(11 downto 0);
        variable v_dy : signed(10 downto 0);
        variable v_sy, v_su, v_sv : unsigned(11 downto 0);
        variable v_d  : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            -- (stage numbers in this process leave out the 5 clocks of the
            -- virtual-to-pixel and bank steps: "7" is 12 clocks after data_in)
            -- 7: fetch the last closed bank; U/V swapped where this row's
            --    parity differs from the capture row's.  Dither cell index.
            if s_rbank = '1' then
                v_y := unsigned(s_rdY1); v_u := unsigned(s_rdU1) & "00"; v_v := unsigned(s_rdV1) & "00";
            else
                v_y := unsigned(s_rdY0); v_u := unsigned(s_rdU0) & "00"; v_v := unsigned(s_rdV0) & "00";
            end if;
            s_y7 <= v_y;
            if s_swap = '1' then s_u7 <= v_v; s_v7 <= v_u; else s_u7 <= v_u; s_v7 <= v_v; end if;
            v_j := to_integer(s_fdith);
            if v_j = 7 then
                v_xb := s_cb(11); v_yb := s_rbank;       -- Cell: cell column / cell row parity
            else
                v_xb := s_xs(11)(v_j); v_yb := s_dline(v_j);
            end if;
            s_db7 <= (v_xb xor v_yb) & v_yb;            -- 2x2 Bayer index
            if v_j = 0 then s_don7 <= '0'; else s_don7 <= '1'; end if;
            -- 8: luma - black; chroma as sign and strength
            s_db8 <= s_db7; s_don8 <= s_don7;
            if s_y7 < 64 then s_a8 <= (others => '0'); else s_a8 <= s_y7 - 64; end if;
            for i in 0 to 1 loop
                if i = 0 then v_c := s_u7; else v_c := s_v7; end if;
                s_neg(8)(i) <= not v_c(9);
                if v_c(9) = '1' then s_m8(i) <= '0' & v_c(8 downto 0);
                else s_m8(i) <= to_unsigned(512, 10) - v_c; end if;
            end loop;
            for i in 9 to 13 loop s_neg(i) <= s_neg(i - 1); end loop;
            -- 9: luma * 1.168 (= 1023/876) in two halves; chroma level
            s_db9 <= s_db8; s_don9 <= s_don8;
            s_n19 <= resize(s_a8, 11) + resize(shift_right(s_a8, 3), 11);
            s_n29 <= resize(shift_right(s_a8, 5), 7) + resize(shift_right(s_a8, 7), 7) + resize(shift_right(s_a8, 8), 7);
            -- 9, 10: strength x 2.28 (0..448 -> 0..1023); 11: x (levels - 1);
            -- 12: + rounding / dither -> level; 13: level -> strength; 14: 512 +- it
            for i in 0 to 1 loop
                s_mn9(i) <= shift_left(resize(s_m8(i), 12), 1) + resize(s_m8(i)(9 downto 2), 12);
                if s_m8(i) > 448 then s_md(9)(i) <= to_unsigned(448, 9); else s_md(9)(i) <= s_m8(i)(8 downto 0); end if;
                v_n := resize(s_mn9(i), 11) + resize(s_md(9)(i)(8 downto 5), 11);
                if s_mn9(i) >= 1010 or v_n(10) = '1' then s_mn10(i) <= (others => '1'); else s_mn10(i) <= v_n(9 downto 0); end if;
                s_mp11(i) <= f_xn1(s_mn10(i), s_zc);
                if s_don11 = '1' then
                    case to_integer(s_db11) is
                        when 0 => v_dc := s_cd0;
                        when 1 => v_dc := s_cd1;
                        when 2 => v_dc := s_cd2;
                        when others => v_dc := s_cd3;
                    end case;
                else
                    v_dc := s_cqh;
                end if;
                v_q := s_mp11(i) + v_dc;
                s_ck12(i) <= v_q(13 downto 10);
                if s_zc = 7 then s_mk13(i) <= s_md(12)(i); else s_mk13(i) <= f_crep(s_zc, s_ck12(i)); end if;
                if s_neg(13)(i) = '1' then s_cq14(i) <= to_unsigned(512, 10) - s_mk13(i);
                else s_cq14(i) <= to_unsigned(512, 10) + s_mk13(i); end if;
            end loop;
            for i in 10 to 12 loop s_md(i) <= s_md(i - 1); end loop;
            s_cq15 <= s_cq14;
            -- 10: normalized luma 0..1023
            s_db10 <= s_db9; s_don10 <= s_don9;
            v_n := s_n19 + resize(s_n29, 11);
            if v_n(10) = '1' then s_yn10 <= (others => '1'); else s_yn10 <= v_n(9 downto 0); end if;
            s_db11 <= s_db10; s_don11 <= s_don10;
            -- 11: dither (signed, mean 0)
            if s_don10 = '1' then
                case to_integer(s_db10) is
                    when 0 => v_dy := s_ld0;
                    when 1 => v_dy := s_ld1;
                    when 2 => v_dy := s_ld2;
                    when others => v_dy := s_ld3;
                end case;
            else
                v_dy := (others => '0');
            end if;
            v_t := signed(resize(s_yn10, 12)) + resize(v_dy, 12);
            if v_t < 0 then s_t11 <= (others => '0');
            elsif v_t > 1023 then s_t11 <= (others => '1');
            else s_t11 <= unsigned(v_t(9 downto 0)); end if;
            -- 12: x levels: the top 4 bits are the level; 13: level k of N ->
            --     k x 1023 / (N - 1)
            s_p12 <= f_xn(s_t11, s_zl); s_t12 <= s_t11;
            if s_zl = 7 then s_rep13 <= s_t12(9 downto 2) & s_t12(9 downto 8);
            else s_rep13 <= f_lrep(s_zl, s_p12(13 downto 10)); end if;
            -- 14, 15: back to the video range, 64 + rep * 0.855
            s_d114 <= s_rep13 - shift_right(s_rep13, 3);
            s_d214 <= resize(shift_right(s_rep13, 6), 5) + resize(shift_right(s_rep13, 8), 5);
            s_yq15 <= 64 + s_d114 - resize(s_d214, 10);
            -- 16: outside the line the last pixel stays, so that it is its own
            --     neighbour on the right in the smoothing
            if s_avid_sr(19) = '1' then
                s_y15 <= s_yq15; s_u15 <= s_cq15(0); s_v15 <= s_cq15(1);
            end if;
            -- 17, 18: horizontal [1 2 1]/4 on Y/U/V (g1 the centre); the first
            --     pixel is its own neighbour on the left
            s_g1y <= s_y15; s_g1u <= s_u15; s_g1v <= s_v15;
            if s_avid_sr(21) = '0' then
                s_g2y <= s_y15; s_g2u <= s_u15; s_g2v <= s_v15;
            else
                s_g2y <= s_g1y; s_g2u <= s_g1u; s_g2v <= s_g1v;
            end if;
            v_sy := resize(s_g2y, 12) + shift_left(resize(s_g1y, 12), 1) + resize(s_y15, 12);
            v_su := resize(s_g2u, 12) + shift_left(resize(s_g1u, 12), 1) + resize(s_u15, 12);
            v_sv := resize(s_g2v, 12) + shift_left(resize(s_g1v, 12), 1) + resize(s_v15, 12);
            s_y17 <= v_sy(11 downto 2); s_u17 <= v_su(11 downto 2); s_v17 <= v_sv(11 downto 2);
            -- 19: luma toward black, 64 + 13/16 (y - 64) (white 940 -> 777); gate
            v_d := s_y17 - 64;
            if s_avid_sr(22) = '1' then
                s_y18 <= s_y17 - shift_right(v_d, 3) - shift_right(v_d, 4);
                s_u18 <= s_u17; s_v18 <= s_v17;
            else
                s_y18 <= to_unsigned(64, 10); s_u18 <= to_unsigned(512, 10); s_v18 <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_pix;

    data_out.y       <= std_logic_vector(s_y18);
    data_out.u       <= std_logic_vector(s_u18);
    data_out.v       <= std_logic_vector(s_v18);
    data_out.hsync_n <= s_hsync_sr(C_LAT - 1);
    data_out.vsync_n <= s_vsync_sr(C_LAT - 1);
    data_out.field_n <= s_field_sr(C_LAT - 1);
    data_out.avid    <= s_avid_sr(C_LAT - 1);

end architecture shearposter;
