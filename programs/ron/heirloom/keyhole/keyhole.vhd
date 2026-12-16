-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Keyhole v0.3.0 -- Heirloom photo set 2, program 5, rebuilt from the photo WIN_20220410_15_16_18.
-- v0.3.0 (2026-12-15): uniform Heirloom controls (K4 Motion, K5 Palette, S10 Dome, S11 default Osc).
--
-- The photo: an arch of hard colour bands (orange, dark, green, teal, blue, violet, magenta, red) around a flat
-- salmon core with an orange / olive rim; a grey bell-shaped key (window) with slats in the core, black-and-white
-- zebra teeth hanging from its lower edge, a white dome with grey bars at the lower left and stacked colour
-- shelves in the lower corners (the photo's coral strands in the dome were cut for fit).  One scalar field read
-- through a palette:
--
--   f = gd (R - rho0 s) + camera bend,  R^2 = dx^2 + (dy / 2)^2 about (AX + sway, 1080 + 359 s)  (S9: |dx| + c)
--   R from a second-order DDA of gd^2 R^2 per pixel (no per-pixel multiply), a normalised square-root ROM with
--   linear interpolation, then a warp ROM f -> palette phase (the photo's uneven band spacing), the core / rim
--   ramp below f = 89.5 px, and an equalising shift of the band widths at high density (thin-band rule)
--
--   K1  Bands   band density 0.25x .. 2.82x about the core edge (equal band widths crossfade in above 1.38x)
--   K2  Window  the key's size about its top (0 closed .. 1023 twice the photo)
--   K3  Teeth   tooth length, fourth power (0 a clean edge .. 1023 a curtain)
--   K4  Motion  depth of the LFO bank (palette phase, arch sway, opening breath, window size, window drift,
--               tooth drip + length, dome rise, shelf slide); was K5
--   K5  Palette ten steps: Photo, Neon (pink, cyan, lime on black; was S10), then the shared steps Vega .. Gold
--               (C_KPAL, keyed on the palette index: see stage 18)
--   K6  Camera  the subject reshapes the drawing (law (K6 + K6^2) / 2; no camera luma reaches a pixel): the bands
--               bend around it (peak ~90 virtual px at 100 %), the window's width per line, each tooth's length
--               (held per tooth), the dome's width per line, the slats' thickness and the shelves' inner ends
--               follow it
--   S7  Core    Flat / Banded (the band cycle continues inside the core)
--   S8  Greys   Mono / Tint (window, teeth and dome greys through the band palette)
--   S9  Arch    Round / Pointed (a gothic arch: two offset circles meeting in a point)
--   S10 Dome    Cap / High: the dome radius and rise (was the K4 knob) at 512 (the photo's cap) / 900
--   S11 Source  Video / Osc
--   P12 Arch    the opening: 0 a small door at the bottom centre .. 50 % the photo .. 100 % wider than the screen
--
-- Engine: a microcoded field machine (256 x 48 program ROM, 128 x 16 register file in block RAM, one serial
-- multiplier, exp ROM, restoring divider) runs the glides, 8 LFOs and every field constant at each field start;
-- a per-line engine on its own multiplier (the next line's arch start, window / teeth / dome / shelf extents),
-- per-pixel accumulators, a 21-stage pixel path, a 7-stage element path beside it.  Camera: 8-px cell sums, two
-- vertical one-poles per cell in block RAM and two horizontal one-poles reading the line above 24 cells ahead
-- (lag compensation), AC-coupled to the last field's mean; one smooth signal gives the bend and the push P.
-- Virtual 1080-line coordinates (SD shows the centre 4:3 = the photo).  Output conditioning: chroma
-- [1 2 2 2 2 2 2 2 1]/16 (8-sample FF delay, per-line resync), luma [1 2 1]/4 and x 13/16, blanking
-- gate.  Colours in the hardware convention (u = Cr).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.keyhole_pkg.all;
use work.all;

architecture keyhole of program_top is
    constant C_LAT : integer := 28;   -- = processing_delay_clks

    function f_vstep_y(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(1138, 12);
            when 4          => return to_unsigned(576, 12);
            when 8          => return to_unsigned(960, 12);
            when 12         => return to_unsigned(480, 12);
            when 5 | 6 | 14 => return to_unsigned(384, 12);
            when 1 | 2 | 10 => return to_unsigned(512, 12);
            when others     => return to_unsigned(256, 12);
        end case;
    end function;
    -- x step in h (half virtual px) per pixel: 1080 = 2, 720p = 3, SD = 4 (SD = the centre 1440 virtual px)
    function f_vstep_x(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 4 | 8 | 12 => return to_unsigned(4, 3);
            when 5 | 6 | 14     => return to_unsigned(3, 3);
            when others         => return to_unsigned(2, 3);
        end case;
    end function;
    -- oscillator lattice: y step per line = ys * 121 / 256
    function f_oys(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(537, 10);
            when 4          => return to_unsigned(272, 10);
            when 8          => return to_unsigned(453, 10);
            when 12         => return to_unsigned(226, 10);
            when 5 | 6 | 14 => return to_unsigned(181, 10);
            when 1 | 2 | 10 => return to_unsigned(242, 10);
            when others     => return to_unsigned(121, 10);
        end case;
    end function;
    -- 2^30 / (8-px cells per field), for the field mean of the camera luma
    function f_rc(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(49710, 16);
            when 8          => return to_unsigned(41425, 16);
            when 4          => return to_unsigned(24855, 16);
            when 12         => return to_unsigned(20712, 16);
            when 1 | 2 | 10 => return to_unsigned(8285, 16);
            when 5 | 6 | 14 => return to_unsigned(9321, 16);
            when others     => return to_unsigned(4143, 16);
        end case;
    end function;
    function f_tri7(v : unsigned(7 downto 0)) return unsigned is
    begin
        if v(7) = '1' then return not v(6 downto 0); else return v(6 downto 0); end if;
    end function;
    function f_abs(v : signed) return signed is
    begin
        if v(v'high) = '1' then return (not v) + 1; else return v; end if;
    end function;
    function f_neg(v : signed) return signed is
    begin
        return (not v) + 1;
    end function;
    -- a 10-bit knob value minus 512, as a signed value (no adder: the top bit flips)
    function f_flip(k : unsigned(9 downto 0)) return signed is
        variable v : signed(9 downto 0);
    begin
        v := signed((not k(9)) & k(8 downto 0));
        return v;
    end function;
    function f_clamp10(v : signed(11 downto 0)) return unsigned is
    begin
        if v(11) = '1' then return to_unsigned(0, 10);
        elsif v(10) = '1' then return to_unsigned(1023, 10);
        else return unsigned(v(9 downto 0)); end if;
    end function;
    -- 2^(e/256) in Q12 from the ROM mantissa (Q15) and the octave sh = e >> 8 (-4 .. 3)
    function f_exs(m : unsigned(15 downto 0); sh : signed(2 downto 0)) return unsigned is
    begin
        case to_integer(sh) is
            when 3      => return m;
            when 2      => return shift_right(m, 1);
            when 1      => return shift_right(m, 2);
            when 0      => return shift_right(m, 3);
            when -1     => return shift_right(m, 4);
            when -2     => return shift_right(m, 5);
            when -3     => return shift_right(m, 6);
            when others => return shift_right(m, 7);
        end case;
    end function;

    -- x >= k against a constant as plain logic (yosys makes every compare a carry chain, about 1 LC per bit):
    -- from the lsb up, r = (x >= k) over the bits so far; f_ges: signed, through offset binary.  Exhaustively
    -- checked against ">=" in GHDL for every width / constant used here (.heirloom_work/rb_keyhole/tb_ge)
    function f_geu(x : unsigned; k : natural) return std_logic is
        variable xv : unsigned(x'length - 1 downto 0) := x;
        variable kv : unsigned(x'length - 1 downto 0) := to_unsigned(k, x'length);
        variable r  : std_logic := '1';
    begin
        for i in 0 to x'length - 1 loop
            if kv(i) = '1' then r := xv(i) and r; else r := xv(i) or r; end if;
        end loop;
        return r;
    end function;

    function f_ges(x : signed; k : integer) return std_logic is
        variable xu : unsigned(x'length - 1 downto 0) := unsigned(x);
        variable ku : unsigned(x'length - 1 downto 0) := unsigned(to_signed(k, x'length));
    begin
        xu(x'length - 1) := not xu(x'length - 1);
        ku(x'length - 1) := not ku(x'length - 1);
        return f_geu(xu, to_integer(ku));
    end function;

    -- w + p for a half-width under the camera push: a push that would take it below the floor stops at
    -- min(w, floor) (never vanishes, never grows by the floor); 13 bits (the dome's x distance stays < 4095, so
    -- this equals the model's clamp at 4095)
    function f_floor(w : unsigned(11 downto 0); p : signed(9 downto 0)) return unsigned is
        variable v : signed(13 downto 0);
    begin
        v := signed(resize(w, 14)) + resize(p, 14);
        if f_ges(v, C_KH_FLW) = '0' then
            if f_geu(w, C_KH_FLW) = '0' then return resize(w, 13); else return to_unsigned(C_KH_FLW, 13); end if;
        else
            return unsigned(v(12 downto 0));
        end if;
    end function;

    -- the per-line engine's stripe slots (neck slats, body slats)
    function slot_sw(s : unsigned(3 downto 0)) return boolean is
    begin
        return s = 7 or s = 8;
    end function;

    -- field machine clamp limits (post 2..7)
    function f_lim(p : unsigned(2 downto 0)) return signed is
    begin
        case to_integer(p) is
            when 2      => return to_signed(15, 34);
            when 3      => return to_signed(255, 34);
            when 4      => return to_signed(1023, 34);
            when 5      => return to_signed(1024, 34);
            when 6      => return to_signed(4096, 34);
            when others => return to_signed(63, 34);
        end case;
    end function;

    attribute no_rw_check : boolean;
    -- camera cell stores, one address register for all three (the pixel stream reads 1 + A cells ahead at a
    -- cell's first pixel, the update reads the cell itself from its fourth, the blank load reads cell 1 + A): the
    -- vertical pole m1, the slew-limited signal S (written by the stream's x limit at a cell's fifth
    -- pixel and by the update's y limit at its sixth), the top store T (the first line's S: the next field's first
    -- line streams from it)
    type t_tram is array (0 to 255) of std_logic_vector(15 downto 0);
    signal lb : t_tram := (others => (others => '0'));
    attribute no_rw_check of lb : signal is true;
    signal s_lb_ra : unsigned(7 downto 0) := (others => '0');
    signal s_lb_q  : std_logic_vector(15 downto 0) := (others => '0');      -- m1 (13 bits, units of 8 v)
    signal sr : t_tram := (others => (others => '0'));
    attribute no_rw_check of sr : signal is true;
    signal s_s_q  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_swe  : std_logic;
    signal s_swa  : unsigned(7 downto 0);
    signal s_swd  : std_logic_vector(15 downto 0);
    signal tr : t_tram := (others => (others => '0'));
    attribute no_rw_check of tr : signal is true;
    signal s_t_q  : std_logic_vector(15 downto 0) := (others => '0');
    -- camera tables, loaded after each field program: index a = h2 >> 5, bend (a kb) >> 7, P / 2 = (a kp) >> 9
    type t_bt is array (0 to 511) of std_logic_vector(15 downto 0);
    type t_pt is array (0 to 511) of std_logic_vector(7 downto 0);
    signal bt : t_bt := (others => (others => '0'));
    signal pt : t_pt := (others => (others => '0'));
    attribute no_rw_check of bt : signal is true;
    attribute no_rw_check of pt : signal is true;
    signal bt_q : std_logic_vector(15 downto 0) := (others => '0');
    signal pt_q : std_logic_vector(7 downto 0) := (others => '0');
    signal tl_i  : unsigned(8 downto 0) := (others => '0');
    signal tl_run : std_logic := '0';
    signal tl_ab, tl_ap : unsigned(18 downto 0) := (others => '0');
    signal tl_bd : std_logic_vector(15 downto 0) := (others => '0');
    signal tl_pd : std_logic_vector(7 downto 0) := (others => '0');
    -- chroma box delay: 7 FF stages + s_csu8 / s_csv8 = the compose-stage U / V of 8 clocks before (v0.3.0: was a
    -- block-RAM ring with the same delay, freed for C_KPAL)
    type t_cdl is array (0 to 6) of unsigned(9 downto 0);
    signal cdu, cdv : t_cdl := (others => (others => '0'));
    signal s_csu8, s_csv8 : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- ROMs (registered address and data)
    signal r_ex_a  : unsigned(7 downto 0) := (others => '0');
    signal r_ex_q  : unsigned(15 downto 0) := (others => '0');
    signal r_sq_a  : unsigned(9 downto 0) := (others => '0');
    signal r_sq_q  : std_logic_vector(15 downto 0) := (others => '0');
    signal r_wp_a  : unsigned(9 downto 0) := (others => '0');
    signal r_wp_q  : unsigned(7 downto 0) := (others => '0');
    signal r_dl_a  : unsigned(6 downto 0) := (others => '0');
    signal r_dl_q  : std_logic_vector(7 downto 0) := (others => '0');
    signal r_pal_a : unsigned(8 downto 0) := (others => '0');
    signal r_pal_q : std_logic_vector(31 downto 0) := (others => '0');
    signal r_wt_a  : unsigned(7 downto 0) := (others => '0');
    signal r_wt_q, r_wt_f : std_logic_vector(15 downto 0) := (others => '0');
    signal r_hl_a  : unsigned(7 downto 0) := (others => '0');
    signal r_hl_q  : unsigned(7 downto 0) := (others => '0');

    -- source side: oscillator lattice and the camera filter
    signal s_ox  : unsigned(15 downto 0) := (others => '0');
    signal s_oy  : unsigned(15 downto 0) := (others => '0');
    signal s_ot  : unsigned(10 downto 0) := (others => '0');   -- 2048 x 128 / 96: whole lattice periods
    signal s_oxs : unsigned(8 downto 0) := to_unsigned(102, 9);
    signal s_oys : unsigned(9 downto 0) := to_unsigned(121, 10);
    signal s_osum : unsigned(7 downto 0) := (others => '0');
    signal s_wcol  : unsigned(10 downto 0) := (others => '0');
    signal s_lin   : unsigned(7 downto 0) := (others => '0');
    signal s_lav, s_f1, s_f2, s_first, s_ffirst : std_logic := '0';
    signal s_lc    : unsigned(2 downto 0) := (others => '0');
    signal s_lcell, s_fcell, s_wcell : unsigned(7 downto 0) := (others => '0');
    signal s_acc, s_sum8 : unsigned(10 downto 0) := (others => '0');
    signal s_old1, s_new1 : unsigned(12 downto 0) := (others => '0');   -- m1 (units of 8 v)
    signal s_olds : unsigned(11 downto 0) := (others => '0');            -- S above
    signal s_cw   : signed(13 downto 0) := (others => '0');      -- 32 mean - m1 (S = 2 cw, saturated)
    signal s_ylo  : signed(12 downto 0) := (others => '0');      -- S above - BYP
    signal s_yhi  : unsigned(12 downto 0) := (others => '0');    -- S above + BYS
    signal s_sat, s_snew : unsigned(11 downto 0) := (others => '0');
    signal s_f3, s_f4, s_f5 : std_logic := '0';     -- the update's stages (s_olds, s_wcell, s_ffirst hold 8 clocks)
    signal s_sv   : unsigned(11 downto 0) := (others => '0');    -- the stream's sample (S or T, 1 + A ahead)
    signal s_X    : unsigned(11 downto 0) := (others => '0');    -- x-limited stream value
    signal s_xl   : signed(12 downto 0) := (others => '0');      -- X - BX
    signal s_xh   : unsigned(12 downto 0) := (others => '0');    -- X + BX
    signal s_sca  : unsigned(7 downto 0) := (others => '0');     -- the stream's cell (write-back address)
    signal s_scv, s_stw : std_logic := '0';                      -- unclamped; write-back pulse
    signal s_hm1, s_hm2 : unsigned(15 downto 0) := (others => '0');
    signal s_a1, s_a2, s_a3 : std_logic := '0';                   -- source avid 1 / 2 / 3 clocks late (stream)
    signal s_shc : unsigned(4 downto 0) := (others => '0');       -- stream blank clocks (hold 16, load at 16)
    signal s_lastc : unsigned(7 downto 0) := (others => '0');
    signal s_da0, s_da : unsigned(8 downto 0) := (others => '0');
    signal bt_f  : unsigned(11 downto 0) := (others => '0');
    signal pt_f  : unsigned(7 downto 0) := (others => '0');
    signal s_bend : signed(12 downto 0) := (others => '0');
    signal s_bc   : signed(17 downto 0) := (others => '0');      -- bend - crho (quarter px), added at stage 8
    signal s_P    : signed(9 downto 0) := (others => '0');       -- element push (h), read at stage 11
    signal s_sum : unsigned(25 downto 0) := (others => '0');

    -- timing / zone / width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_ys   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_xs   : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_sd   : std_logic := '0';                                 -- SD: x0 = 480 h
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);

    signal s_s7, s_s8, s_s9, s_s10, s_src : std_logic := '0';   -- s_s10: S10 Dome (v0.3.0)
    -- K5 Palette (v0.3.0, uniform Heirloom controls): 0 Photo, 1 Neon (s_pal: the palette ROM's second bank), 2..9
    -- the shared steps (s_kpon) through C_KPAL, keyed on the palette index (stage 18)
    constant C_DOME_HI : integer := 900;                          -- S10 Dome High (the K4 value it replaces)
    signal s_pali : unsigned(3 downto 0) := (others => '0');
    signal s_k5p  : unsigned(13 downto 0) := (others => '0');   -- K5 x 10: step = bits 13..10
    signal s_pal, s_kpon : std_logic := '0';
    signal kp_a   : unsigned(8 downto 0) := (others => '0');
    signal kp_q, kp_f : std_logic_vector(15 downto 0) := (others => '0');
    signal s_fc  : unsigned(15 downto 0) := (others => '0');     -- field counter (LFO phase = fc * inc)

    -- the field machine
    constant C_SNAP : boolean := false;                          -- sim copies: the glide jumps to the knob
    constant ST_IDLE : unsigned(3 downto 0) := x"0";
    constant ST_INIT : unsigned(3 downto 0) := x"1";
    constant ST_DEC  : unsigned(3 downto 0) := x"2";
    constant ST_RB   : unsigned(3 downto 0) := x"3";
    constant ST_RK   : unsigned(3 downto 0) := x"4";
    constant ST_LA   : unsigned(3 downto 0) := x"5";
    constant ST_LB   : unsigned(3 downto 0) := x"6";
    constant ST_MUL  : unsigned(3 downto 0) := x"7";
    constant ST_EXW  : unsigned(3 downto 0) := x"8";
    constant ST_DIV  : unsigned(3 downto 0) := x"9";
    constant ST_SHF  : unsigned(3 downto 0) := x"A";
    constant ST_ADD  : unsigned(3 downto 0) := x"B";
    constant ST_P1   : unsigned(3 downto 0) := x"C";
    constant ST_P2   : unsigned(3 downto 0) := x"D";
    constant ST_WR   : unsigned(3 downto 0) := x"E";
    signal rf    : t_c_kh_rf0 := C_KH_RF0;
    attribute no_rw_check of rf : signal is true;
    signal rf_q  : std_logic_vector(15 downto 0) := (others => '0');
    signal rf_ra, rf_wa : unsigned(6 downto 0) := (others => '0');
    signal rf_wd : std_logic_vector(15 downto 0) := (others => '0');
    signal rf_we : std_logic := '0';
    signal pc    : unsigned(7 downto 0) := (others => '0');
    signal uc_q  : std_logic_vector(47 downto 0) := (others => '0');
    signal m_st  : unsigned(3 downto 0) := ST_IDLE;
    signal m_cnt, m_shn : unsigned(4 downto 0) := (others => '0');
    signal u_op  : unsigned(1 downto 0) := (others => '0');
    signal u_ldx : unsigned(3 downto 0) := (others => '0');
    signal u_b, u_k, u_d : unsigned(6 downto 0) := (others => '0');
    signal u_sh  : unsigned(4 downto 0) := (others => '0');
    signal u_am  : unsigned(1 downto 0) := (others => '0');
    signal u_ng, u_nm : std_logic := '0';
    signal u_post : unsigned(2 downto 0) := (others => '0');
    signal u_o   : unsigned(5 downto 0) := (others => '0');
    signal m_af  : std_logic_vector(15 downto 0) := (others => '0');
    signal m_a   : signed(16 downto 0) := (others => '0');
    signal m_p   : signed(33 downto 0) := (others => '0');
    signal m_k, m_k1 : signed(16 downto 0) := (others => '0');
    signal m_res : signed(33 downto 0) := (others => '0');
    signal m_neg, m_gt : std_logic := '0';
    signal m_oct : signed(2 downto 0) := (others => '0');
    signal m_done, m_done1, m_done2 : std_logic := '0';
    -- reciprocal unit: floor(2^n / d)
    signal dv_d  : unsigned(15 downto 0) := (others => '1');
    signal dv_r  : unsigned(16 downto 0) := (others => '0');
    signal dv_q  : unsigned(23 downto 0) := (others => '0');
    signal dv_n  : unsigned(4 downto 0) := (others => '0');
    -- the per-line engine's serial multiplier
    signal f_a   : unsigned(19 downto 0) := (others => '0');
    signal f_b   : unsigned(15 downto 0) := (others => '0');
    signal f_acc : unsigned(35 downto 0) := (others => '0');
    signal z_fa  : unsigned(19 downto 0) := (others => '0');
    signal z_fb  : signed(16 downto 0) := (others => '0');      -- signed operand; |z_fb| loads f_b
    signal z_neg, z_sgn : std_logic := '0';

    -- field constants
    signal c_off   : signed(6 downto 0) := (others => '0');      -- palette LFO (mod 128)
    signal c_offm8 : unsigned(6 downto 0) := to_unsigned(120, 7);
    signal c_alpha : unsigned(3 downto 0) := (others => '0');
    signal c_mm    : unsigned(15 downto 0) := to_unsigned(32768, 16);
    signal c_kk    : signed(2 downto 0) := (others => '0');
    signal c_axc2, c_slh, c_srh : unsigned(11 downto 0) := (others => '0');
    signal c_zf    : unsigned(5 downto 0) := (others => '0');
    signal c_cy4   : unsigned(14 downto 0) := (others => '0');
    signal c_crho  : unsigned(14 downto 0) := (others => '0');
    signal c_A     : unsigned(31 downto 0) := (others => '0');
    signal c_D0    : signed(23 downto 0) := (others => '0');
    signal c_DD    : unsigned(13 downto 0) := (others => '0');
    signal c_DDJ   : unsigned(23 downto 0) := (others => '0');
    signal c_s2sw  : unsigned(12 downto 0) := (others => '0');
    signal c_top2  : unsigned(11 downto 0) := (others => '0');
    signal c_wb2   : unsigned(12 downto 0) := (others => '0');
    signal c_wxh   : unsigned(12 downto 0) := to_unsigned(1920, 13);
    signal c_hwbh  : unsigned(10 downto 0) := (others => '0');
    signal c_invh, c_invt : unsigned(19 downto 0) := (others => '0');
    signal c_hon, c_ton : std_logic := '0';
    signal c_col0  : unsigned(5 downto 0) := (others => '0');
    signal c_cph0  : unsigned(6 downto 0) := (others => '0');
    signal c_sl1k, c_sl2k : unsigned(7 downto 0) := (others => '0');
    signal c_dcy   : unsigned(11 downto 0) := (others => '0');
    signal c_dtop  : signed(12 downto 0) := (others => '0');
    signal c_dcxh  : unsigned(10 downto 0) := (others => '0');
    signal c_rd2   : unsigned(23 downto 0) := (others => '0');
    signal c_cdb   : unsigned(12 downto 0) := (others => '0');
    signal c_db95  : unsigned(7 downto 0) := (others => '0');
    signal c_spg   : unsigned(12 downto 0) := (others => '0');
    signal c_nb    : unsigned(4 downto 0) := (others => '0');
    signal c_kp    : unsigned(7 downto 0) := (others => '0');
    signal c_kb    : unsigned(7 downto 0) := (others => '0');
    signal c_mean  : unsigned(7 downto 0) := (others => '0');
    signal c_bx    : unsigned(11 downto 0) := (others => '1');   -- camera slews (units of 4 v): x per cell,
    signal c_byp   : unsigned(10 downto 0) := (others => '1');   -- y per line falling / rising
    signal c_bys   : unsigned(9 downto 0) := (others => '1');
    signal c_ab    : unsigned(5 downto 0) := to_unsigned(4, 6);  -- the stream's read-ahead 1 + A (cells)

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_start : std_logic := '0';

    -- per-line engine (on the shared multiplier: the next line's values) and the line registers
    signal e_yn   : unsigned(19 downto 0) := (others => '0');
    signal pl_go, pl_run, pl_pre, pl_ld : std_logic := '0';
    signal pl_slot : unsigned(3 downto 0) := (others => '0');
    signal pl_ph  : unsigned(4 downto 0) := (others => '0');
    signal pl_y   : unsigned(10 downto 0) := (others => '0');
    signal p_dy4  : unsigned(14 downto 0) := (others => '0');
    signal p_dyw2, p_ty2, p_yy : signed(13 downto 0) := (others => '0');
    signal p_dyd  : unsigned(11 downto 0) := (others => '0');
    signal p_ysh  : signed(11 downto 0) := (others => '0');
    signal p_v4   : unsigned(15 downto 0) := (others => '0');
    signal p_t16  : unsigned(15 downto 0) := (others => '0');
    signal p_W    : unsigned(9 downto 0) := (others => '0');
    signal p_dW   : signed(5 downto 0) := (others => '0');
    signal p_B    : unsigned(8 downto 0) := (others => '0');
    signal p_dB   : signed(6 downto 0) := (others => '0');
    signal p_hw2  : unsigned(10 downto 0) := (others => '0');
    signal p_base : unsigned(10 downto 0) := (others => '0');
    signal p_ph   : unsigned(15 downto 0) := (others => '0');
    signal p_sl1, p_sl2, p_ton0 : std_logic := '0';
    signal p_qt   : unsigned(7 downto 0) := (others => '0');
    signal p_lim  : signed(11 downto 0) := (others => '0');
    signal p_w2   : signed(25 downto 0) := (others => '0');
    signal p_bph  : unsigned(15 downto 0) := (others => '0');
    signal p_spf  : unsigned(7 downto 0) := (others => '0');
    signal p_bar  : unsigned(4 downto 0) := (others => '0');
    signal sq_v   : unsigned(23 downto 0) := (others => '0');
    signal sq_rem : unsigned(14 downto 0) := (others => '0');
    signal sq_root : unsigned(11 downto 0) := (others => '0');
    signal sq_n   : unsigned(3 downto 0) := (others => '0');
    signal r_z    : unsigned(5 downto 0) := (others => '0');
    signal r_yp   : unsigned(10 downto 0) := (others => '0');
    signal r_T0   : unsigned(31 downto 0) := (others => '0');
    signal r_won, r_ton, r_don, r_son : std_logic := '0';
    signal r_hw   : unsigned(11 downto 0) := (others => '0');
    signal r_lim  : unsigned(10 downto 0) := (others => '0');
    signal p_hwb  : unsigned(10 downto 0) := (others => '0');
    signal p_thr  : unsigned(15 downto 0) := (others => '0');    -- stripe threshold moved by the push
    -- camera push latched at the window axis / dome centre (c: this line, e: the engine's, two lines back)
    signal x_wlc, x_wle, x_dlc, x_dle : signed(9 downto 0) := (others => '0');
    signal x_warm, x_darm : std_logic := '0';
    signal r_dw   : unsigned(12 downto 0) := (others => '0');
    signal r_lw   : unsigned(10 downto 0) := (others => '0');
    signal r_qt   : unsigned(7 downto 0) := (others => '1');
    signal r_ld   : unsigned(9 downto 0) := (others => '0');
    signal r_sp   : unsigned(5 downto 0) := (others => '0');
    signal l_won, l_ton, l_don, l_son : std_logic := '0';
    signal l_hw   : unsigned(11 downto 0) := (others => '0');
    signal l_lim  : unsigned(10 downto 0) := (others => '0');
    signal l_dw   : unsigned(12 downto 0) := (others => '0');
    signal l_lw   : unsigned(10 downto 0) := (others => '0');
    signal l_qt   : unsigned(7 downto 0) := (others => '1');
    signal l_ld   : unsigned(9 downto 0) := (others => '0');
    signal l_sp   : unsigned(5 downto 0) := (others => '0');
    signal l_z0   : unsigned(5 downto 0) := (others => '0');

    -- per-pixel accumulators (stage 0: the arch DDA; stage 10: the element coordinates)
    signal a_T    : unsigned(31 downto 0) := (others => '0');
    signal a_D    : signed(23 downto 0) := (others => '0');
    signal a_X    : unsigned(11 downto 0) := (others => '0');
    signal a_ge, a_xr : std_logic := '0';
    signal b_X    : unsigned(11 downto 0) := (others => '0');
    signal b_cph  : unsigned(6 downto 0) := (others => '0');
    signal b_col  : unsigned(7 downto 0) := (others => '0');
    signal b_z    : unsigned(5 downto 0) := (others => '0');
    signal b_cs   : std_logic := '0';                             -- the stage-10 pixel starts a tooth column

    -- pixel path (the field index)
    signal p1_T   : unsigned(31 downto 0) := (others => '0');
    signal p1_j   : unsigned(3 downto 0) := (others => '0');
    signal p2_d, p3_d, p4_d : unsigned(5 downto 0) := (others => '0');
    signal p2_jk, p3_jk, p4_jk, p5_jk, p6_jk : unsigned(3 downto 0) := (others => '0');
    signal p4_sq  : std_logic_vector(15 downto 0) := (others => '0');
    signal p5_ip  : unsigned(9 downto 0) := (others => '0');
    signal p5_root : unsigned(11 downto 0) := (others => '0');
    signal p6_r12 : unsigned(12 downto 0) := (others => '0');
    signal p7_r4  : unsigned(15 downto 0) := (others => '0');
    signal p8_f4  : signed(17 downto 0) := (others => '0');
    signal p9_s1, p9_f3, p10_s : unsigned(8 downto 0) := (others => '0');
    signal p9_lo, p9_hi, p9_rb, p10_lo, p10_hi, p10_rb, p11_lo, p11_hi, p11_rb : std_logic := '0';
    signal p11_w  : unsigned(7 downto 0) := (others => '0');
    signal p11_lin : unsigned(6 downto 0) := (others => '0');
    signal p12_idx, p13_idx, p14_idx, p15_idx, p16_idx : unsigned(7 downto 0) := (others => '0');
    signal p13_q, p14_q, p15_q, p16_q : unsigned(6 downto 0) := (others => '0');
    signal p15_dq : std_logic_vector(7 downto 0) := (others => '0');
    signal p16_adj : unsigned(4 downto 0) := (others => '0');
    signal p16_neg : std_logic := '0';
    signal p17_fidx : unsigned(7 downto 0) := (others => '0');
    signal p18_isg, p19_isg, p20_isg : std_logic := '0';
    signal p18_grey, p19_grey, p20_grey : unsigned(9 downto 0) := (others => '0');
    signal p20_pal : std_logic_vector(29 downto 0) := (others => '0');
    -- element path (stages 11 .. 17)
    signal q11_zeb : std_logic := '0';
    signal q11_xm, q11_xp : signed(13 downto 0) := (others => '0');
    signal q11_cs, q12_cs : std_logic := '0';
    signal q13_tp : signed(8 downto 0) := (others => '0');
    signal q11_aw, q11_ad : unsigned(11 downto 0) := (others => '0');
    signal q11_a  : unsigned(5 downto 0) := (others => '0');
    signal q12_win, q12_tx, q12_dome, q12_shx, q12_zeb : std_logic := '0';
    signal q12_d  : unsigned(5 downto 0) := (others => '0');
    signal q13_win, q13_tx, q13_dome, q13_shx, q13_zeb : std_logic := '0';
    signal q13_L  : unsigned(7 downto 0) := (others => '0');
    signal q13_tip : unsigned(4 downto 0) := (others => '0');
    signal q14_win, q14_tx, q14_dome, q14_shx, q14_zeb : std_logic := '0';
    signal q14_lc : unsigned(7 downto 0) := (others => '0');
    signal q14_qtt : unsigned(8 downto 0) := (others => '0');
    signal q15_win, q15_dome, q15_shx, q15_zeb, q15_teeth : std_logic := '0';
    signal q16_teeth, q16_zeb, q16_isg, q16_shelf : std_logic := '0';
    signal q16_g  : unsigned(9 downto 0) := (others => '0');
    signal q17_isg, q17_shelf : std_logic := '0';
    signal q17_grey : unsigned(9 downto 0) := (others => '0');
    signal s_y10  : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u10, s_v10 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_bxh  : std_logic_vector(7 downto 0) := (others => '0');

    -- output conditioning
    signal s_boxu, s_boxv, s_boxud, s_boxvd : unsigned(13 downto 0) := to_unsigned(4096, 14);
    signal s_y11, s_y12, s_y13, s_y14, s_y15, s_y16x : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_yf  : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u16, s_v16 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_yo  : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_uo, s_vo : unsigned(9 downto 0) := to_unsigned(512, 10);

    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_hsync_sr : t_bit_shift := (others => '1');
    signal s_vsync_sr : t_bit_shift := (others => '1');
    signal s_field_sr : t_bit_shift := (others => '1');
    signal s_gav_sr   : t_bit_shift := (others => '0');   -- s_gav_sr(k) = generated avid of the stage-(k+1) pixel
    signal s_gs_sr    : std_logic_vector(9 downto 0) := (others => '0');   -- g_start, k + 1 clocks late

begin

    ---------------------------------------------------------------------------
    -- Block RAMs (collision-free: reads run a cell / six addresses away from the
    -- write) and ROMs
    ---------------------------------------------------------------------------
    p_lb : process(clk)
    begin
        if rising_edge(clk) then
            s_lb_q <= lb(to_integer(s_lb_ra));
            if s_f2 = '1' then lb(to_integer(s_wcell)) <= "000" & std_logic_vector(s_new1); end if;
        end if;
    end process p_lb;

    -- S: the update's y-limited value (its fifth stage) or the stream's x-limited one (never the same clock)
    s_swe <= s_f5 or s_stw;
    s_swa <= s_wcell when s_f5 = '1' else s_sca;
    s_swd <= "0000" & std_logic_vector(s_snew) when s_f5 = '1' else "0000" & std_logic_vector(s_X);
    p_sr : process(clk)
    begin
        if rising_edge(clk) then
            s_s_q <= sr(to_integer(s_lb_ra));
            if s_swe = '1' then sr(to_integer(s_swa)) <= s_swd; end if;
        end if;
    end process p_sr;

    -- camera tables (written for 512 clocks after the field program, in the vblank; read every clock)
    p_bt : process(clk)
    begin
        if rising_edge(clk) then
            bt_q <= bt(to_integer(s_da));
            if tl_run = '1' then bt(to_integer(tl_i)) <= tl_bd; end if;
        end if;
    end process p_bt;

    p_pt : process(clk)
    begin
        if rising_edge(clk) then
            pt_q <= pt(to_integer(s_da));
            if tl_run = '1' then pt(to_integer(tl_i)) <= tl_pd; end if;
        end if;
    end process p_pt;

    -- table loader: entry a = (a kb) >> 7 | min((a kp) >> 9, 255), two accumulators
    p_tl : process(clk)
    begin
        if rising_edge(clk) then
            if m_done = '1' then
                tl_run <= '1'; tl_i <= (others => '0');
                tl_ab <= (others => '0'); tl_ap <= (others => '0');
            elsif tl_run = '1' then
                tl_i <= tl_i + 1;
                tl_ab <= tl_ab + c_kb;
                tl_ap <= tl_ap + c_kp;
                if tl_i = 511 then tl_run <= '0'; end if;
            end if;
        end if;
    end process p_tl;
    tl_bd <= "0000" & std_logic_vector(tl_ab(18 downto 7));
    tl_pd <= x"FF" when tl_ap(18 downto 17) /= "00" else std_logic_vector(tl_ap(16 downto 9));

    p_tr : process(clk)
    begin
        if rising_edge(clk) then
            s_t_q <= tr(to_integer(s_lb_ra));
            if s_f5 = '1' and s_ffirst = '1' then tr(to_integer(s_wcell)) <= "0000" & std_logic_vector(s_snew); end if;
        end if;
    end process p_tr;

    -- chroma box-filter delay: the compose-stage U / V of 8 clocks before, through 7 FF stages and s_csu8 / s_csv8
    -- (the block-RAM ring it replaces had the same delay: write at rc + 6, read rc, RAM register, fabric register)
    p_cring : process(clk)
    begin
        if rising_edge(clk) then
            cdu(0) <= s_u10; cdv(0) <= s_v10;
            for i in 1 to 6 loop
                cdu(i) <= cdu(i - 1); cdv(i) <= cdv(i - 1);
            end loop;
            s_csu8 <= cdu(6);
            s_csv8 <= cdv(6);
        end if;
    end process p_cring;

    -- K5 Palette: the shared table (address at stage 18, read at 19, fabric copy at 20)
    p_kprom : process(clk)
    begin
        if rising_edge(clk) then
            kp_q <= C_KPAL(to_integer(kp_a));
        end if;
    end process p_kprom;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            r_ex_q  <= unsigned(C_KH_EXP2(to_integer(r_ex_a)));
            r_sq_q  <= C_KH_SQRT(to_integer(r_sq_a));
            r_wp_q  <= unsigned(C_KH_WARP(to_integer(r_wp_a)));
            r_dl_q  <= C_KH_DELTA(to_integer(r_dl_a));
            r_pal_q <= C_KH_PAL(to_integer(r_pal_a));
            r_wt_q  <= C_KH_WTAB(to_integer(r_wt_a));
            r_hl_q  <= unsigned(C_KH_HASHL(to_integer(r_hl_a)));
        end if;
    end process p_rom;

    ---------------------------------------------------------------------------
    -- Controls, vblank zone, switch latch, sync delays
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_st : unsigned(3 downto 0);
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            s_ys  <= f_vstep_y(s_tid);
            s_xsr <= f_vstep_x(s_tid);
            s_oys <= f_oys(s_tid);

            -- vblank zone: no avid for 1024 clocks
            if data_in.avid = '1' then
                s_idle <= (others => '0');
            elsif s_idle /= 1023 then
                s_idle <= s_idle + 1;
            end if;
            if s_idle = 1023 then s_zone <= '1'; else s_zone <= '0'; end if;
            s_zone_d <= s_zone;
            s_zgo <= s_zone and not s_zone_d;

            -- width: source avid pixels per line, max over the field
            s_avq <= data_in.avid;
            if data_in.avid = '1' then
                s_hcnt <= s_hcnt + 1;
            elsif s_avq = '1' then
                if s_hcnt > s_wmax then s_wmax <= s_hcnt; end if;
                s_hcnt <= (others => '0');
            end if;

            -- K5 x 10 (step = the top 4 bits), registered every clock, read in the per-field block
            s_k5p <= shift_left(resize(unsigned(registers_in(4)), 14), 3) + shift_left(resize(unsigned(registers_in(4)), 14), 1);
            if s_zgo = '1' then
                s_w <= s_wmax; s_wmax <= (others => '0');
                s_s7  <= registers_in(6)(0);
                s_s8  <= registers_in(6)(1);
                s_s9  <= registers_in(6)(2);
                s_s10 <= registers_in(6)(3);
                s_src <= registers_in(6)(4);
                -- K5 Palette: ten steps (step = knob x 10 / 1024); a new step is taken only an eighth of a step
                -- (13 counts) inside it, the two ends excepted.  The label index the firmware loads at start
                -- (0 = Photo) reads as step 0.  Neon and the shared flag follow the new step in the same field.
                v_st := s_pali;
                if s_k5p(13 downto 10) /= s_pali
                   and (s_k5p(9 downto 7) /= "000" or s_k5p(13 downto 10) = 0)
                   and (s_k5p(9 downto 7) /= "111" or s_k5p(13 downto 10) = 9) then
                    v_st := s_k5p(13 downto 10);
                end if;
                s_pali <= v_st;
                if v_st = 1 then s_pal <= '1'; else s_pal <= '0'; end if;
                if v_st >= 2 then s_kpon <= '1'; else s_kpon <= '0'; end if;
                s_xs  <= s_xsr;
                if s_xsr = 4 then s_oxs <= to_unsigned(204, 9); s_sd <= '1';
                elsif s_xsr = 3 then s_oxs <= to_unsigned(153, 9); s_sd <= '0';
                else s_oxs <= to_unsigned(102, 9); s_sd <= '0'; end if;
            end if;
            s_lastc <= resize(shift_right(s_w - 1, 3), 8);

            -- LFO field count: after the field program read it
            if m_done = '1' then s_fc <= s_fc + 1; end if;

            s_hsync_sr(0) <= data_in.hsync_n; s_vsync_sr(0) <= data_in.vsync_n;
            s_field_sr(0) <= data_in.field_n; s_gav_sr(0) <= g_avid;
            for i in 1 to C_LAT - 1 loop
                s_hsync_sr(i) <= s_hsync_sr(i - 1); s_vsync_sr(i) <= s_vsync_sr(i - 1);
                s_field_sr(i) <= s_field_sr(i - 1); s_gav_sr(i) <= s_gav_sr(i - 1);
            end loop;
            s_gs_sr <= s_gs_sr(8 downto 0) & g_start;
        end if;
    end process p_ctrl;

    ---------------------------------------------------------------------------
    -- Field machine (vblank zone, started at its first clock): register file in
    -- one block RAM (constants preloaded), program in block RAM (keyhole.py
    -- field_asm; imodel runs the same program through field_run).  One
    -- instruction: res = post(K +- (A x B) >> sh), floor shifts, 34-bit result,
    -- the low 16 bits written back, an output register loaded from a slice.
    -- DEC RB RK LA LB (operand reads, data two clocks after the address), MUL
    -- (16 shift-add steps, signed A), SHF (sh arithmetic shifts), ADD, P1 P2
    -- (max 0 / clamp), WR.  EXP: the exp ROM mantissa >> (3 - octave); DIV:
    -- floor(2^sh / A), restoring.
    ---------------------------------------------------------------------------
    p_rf : process(clk)
    begin
        if rising_edge(clk) then
            rf_q <= rf(to_integer(rf_ra));
            if rf_we = '1' then rf(to_integer(rf_wa)) <= rf_wd; end if;
        end if;
    end process p_rf;

    p_fm : process(clk)
        variable v_w  : std_logic_vector(47 downto 0);
        variable v_hi : signed(17 downto 0);
        variable v_ld : unsigned(15 downto 0);
        variable v_r2 : unsigned(16 downto 0);
        variable v_x  : signed(33 downto 0);
        variable v_kk : signed(16 downto 0);
    begin
        if rising_edge(clk) then
            uc_q <= C_KH_UC(to_integer(pc));
            rf_we <= '0'; m_done <= '0';
            m_done1 <= m_done; m_done2 <= m_done1;
            m_k1 <= m_k + 1;

            -- reciprocal unit: r = 2r; subtract d when it fits (one quotient bit per clock)
            if dv_n /= 0 then
                v_r2 := dv_r(15 downto 0) & '0';
                if v_r2 >= resize(dv_d, 17) then
                    dv_r <= v_r2 - resize(dv_d, 17); dv_q <= dv_q(22 downto 0) & '1';
                else
                    dv_r <= v_r2; dv_q <= dv_q(22 downto 0) & '0';
                end if;
                dv_n <= dv_n - 1;
            end if;

            if s_zgo = '1' then
                pc <= (others => '0'); m_st <= ST_INIT; m_cnt <= (others => '0');
            else
                case m_st is
                    when ST_INIT =>                                   -- uc_q = word 0 after two clocks
                        if m_cnt = 2 then m_st <= ST_DEC; end if;
                        m_cnt <= m_cnt + 1;
                    when ST_DEC =>
                        if pc = C_KH_UCN then
                            m_st <= ST_IDLE; m_done <= '1';
                        else
                            v_w := uc_q;
                            u_op  <= unsigned(v_w(1 downto 0));
                            u_ldx <= unsigned(v_w(5 downto 2));
                            rf_ra <= unsigned(v_w(8 downto 2));
                            u_b   <= unsigned(v_w(15 downto 9));
                            u_k   <= unsigned(v_w(22 downto 16));
                            u_d   <= unsigned(v_w(29 downto 23));
                            if C_SNAP and to_integer(unsigned(v_w(47 downto 42))) = C_KH_O_GLIDE then
                                u_sh <= (others => '0');
                            else
                                u_sh <= unsigned(v_w(34 downto 30));
                            end if;
                            u_am   <= unsigned(v_w(36 downto 35));
                            u_ng   <= v_w(37);
                            u_nm   <= v_w(38);
                            u_post <= unsigned(v_w(41 downto 39));
                            u_o    <= unsigned(v_w(47 downto 42));
                            pc <= pc + 1;
                            m_st <= ST_RB;
                        end if;
                    when ST_RB =>
                        rf_ra <= u_b; m_st <= ST_RK;
                    when ST_RK =>                                     -- rf_q = R[a]
                        rf_ra <= u_k; m_af <= rf_q; m_st <= ST_LA;
                    when ST_LA =>                                     -- rf_q = R[b]
                        rf_ra <= (others => '0');
                        if u_op = 1 then
                            case to_integer(u_ldx) is
                                when 0      => v_ld := resize(unsigned(registers_in(0)), 16);
                                when 1      => v_ld := resize(unsigned(registers_in(1)), 16);
                                when 2      => v_ld := resize(unsigned(registers_in(2)), 16);
                                -- v0.3.0: the program's K4 channel (dome) reads the S10 Dome switch, its K5
                                -- channel (LFO depth) the K4 Motion knob
                                when 3      => if s_s10 = '1' then v_ld := to_unsigned(C_DOME_HI, 16);
                                               else v_ld := to_unsigned(512, 16); end if;
                                when 4      => v_ld := resize(unsigned(registers_in(3)), 16);
                                when 5      => v_ld := resize(unsigned(registers_in(5)), 16);
                                when 6      => v_ld := resize(unsigned(registers_in(7)), 16);
                                when 7      => v_ld := s_fc;
                                when 8      => v_ld := s_sum(25 downto 10);
                                when 9      => v_ld := f_rc(s_tid);
                                when 10     => v_ld := resize(s_xs, 16);
                                when 11     => if s_sd = '1' then v_ld := to_unsigned(1, 16); else v_ld := (others => '0'); end if;
                                when 12     => if s_s9 = '1' then v_ld := to_unsigned(C_KH_C9, 16); else v_ld := (others => '0'); end if;
                                when others => v_ld := resize(s_ys, 16);
                            end case;
                            m_a <= signed('0' & v_ld);
                        elsif u_am = 1 then
                            m_a <= signed('0' & m_af);
                        elsif u_am = 2 then
                            m_a <= f_abs(resize(signed(m_af), 17));
                        else
                            m_a <= resize(signed(m_af), 17);
                        end if;
                        m_p <= (others => '0');
                        m_p(15 downto 0) <= signed(rf_q);
                        m_st <= ST_LB;
                    when ST_LB =>                                     -- rf_q = R[k]
                        m_k <= resize(signed(rf_q), 17);
                        m_cnt <= (others => '0'); m_shn <= u_sh;
                        if u_op = 2 then
                            r_ex_a <= unsigned(m_a(7 downto 0)); m_oct <= m_a(10 downto 8);
                            m_st <= ST_EXW;
                        elsif u_op = 3 then
                            dv_d <= unsigned(m_af); dv_r <= to_unsigned(1, 17); dv_q <= (others => '0');
                            dv_n <= u_sh;
                            m_st <= ST_DIV;
                        elsif u_nm = '1' then
                            m_p <= resize(m_a, 34); m_st <= ST_SHF;
                        else
                            m_st <= ST_MUL;
                        end if;
                    when ST_MUL =>
                        if m_p(0) = '1' then v_hi := m_p(33 downto 16) + resize(m_a, 18);
                        else v_hi := m_p(33 downto 16); end if;
                        m_p <= v_hi(17) & v_hi & m_p(15 downto 1);
                        if m_cnt = 15 then m_cnt <= (others => '0'); m_st <= ST_SHF;
                        else m_cnt <= m_cnt + 1; end if;
                    when ST_EXW =>                                    -- exp ROM: address, ROM, fabric copy
                        m_cnt <= m_cnt + 1;
                        if m_cnt = 1 then m_a <= signed('0' & r_ex_q); end if;
                        if m_cnt = 2 then
                            m_p <= resize(m_a, 34);
                            if u_nm = '1' then m_shn <= (others => '0');
                            else m_shn <= unsigned(resize(to_signed(3, 5) - resize(m_oct, 5), 5)); end if;
                            m_cnt <= (others => '0');
                            m_st <= ST_SHF;
                        end if;
                    when ST_DIV =>                                    -- the quotient goes straight out
                        if dv_n = 0 then m_st <= ST_WR; end if;
                    when ST_SHF =>
                        if m_cnt = m_shn then
                            m_st <= ST_ADD;
                        else
                            m_p <= shift_right(m_p, 1); m_cnt <= m_cnt + 1;
                        end if;
                    when ST_ADD =>                                    -- K + P, or K + 1 + not P = K - P
                        if u_ng = '1' then v_x := not m_p; v_kk := m_k1;
                        else v_x := m_p; v_kk := m_k; end if;
                        m_res <= v_x + resize(v_kk, 34);
                        if u_post = 0 then m_st <= ST_WR; else m_st <= ST_P1; end if;
                    when ST_P1 =>
                        m_neg <= m_res(33);
                        if m_res > f_lim(u_post) then m_gt <= '1'; else m_gt <= '0'; end if;
                        m_st <= ST_P2;
                    when ST_P2 =>
                        if m_neg = '1' then
                            m_res <= (others => '0');
                        elsif u_post /= 1 and m_gt = '1' then
                            m_res <= f_lim(u_post);
                        end if;
                        m_st <= ST_WR;
                    when ST_WR =>
                        if u_d /= 0 then
                            rf_we <= '1'; rf_wa <= u_d;
                            if u_op = 3 then rf_wd <= std_logic_vector(dv_q(15 downto 0));      -- DIV: the quotient
                            else rf_wd <= std_logic_vector(m_res(15 downto 0)); end if;
                        end if;
                        case to_integer(u_o) is
                            when C_KH_O_OFF   => c_off   <= m_res(6 downto 0);
                            when C_KH_O_OFFM8 => c_offm8 <= unsigned(m_res(6 downto 0));
                            when C_KH_O_ALPHA => c_alpha <= unsigned(m_res(3 downto 0));
                            when C_KH_O_MM    => c_mm    <= unsigned(m_res(15 downto 0)); c_kk <= m_oct;
                            when C_KH_O_D0    => c_D0    <= m_res(23 downto 0);
                            when C_KH_O_DD    => c_DD    <= unsigned(m_res(13 downto 0));
                            when C_KH_O_DDJ   => c_DDJ   <= unsigned(m_res(23 downto 0));
                            when C_KH_O_AXC2  => c_axc2  <= unsigned(m_res(11 downto 0));
                            when C_KH_O_SLH   => c_slh   <= unsigned(m_res(11 downto 0));
                            when C_KH_O_SRH   => c_srh   <= unsigned(m_res(11 downto 0));
                            when C_KH_O_CRHO  => c_crho  <= unsigned(m_res(14 downto 0));
                            when C_KH_O_CPH0  => c_cph0  <= unsigned(m_res(6 downto 0));
                            when C_KH_O_COL0  => c_col0  <= unsigned(m_res(5 downto 0));
                            when C_KH_O_KP    => c_kp    <= unsigned(m_res(7 downto 0));
                            when C_KH_O_KB    => c_kb    <= unsigned(m_res(7 downto 0));
                            when C_KH_O_MEAN  => c_mean  <= unsigned(m_res(7 downto 0));
                            when C_KH_O_ZF    => c_zf    <= unsigned(m_res(5 downto 0));
                            when C_KH_O_CY4   => c_cy4   <= unsigned(m_res(14 downto 0));
                            when C_KH_O_A     => c_A     <= unsigned(m_res(27 downto 0)) & "0000";
                            when C_KH_O_TOP2  => c_top2  <= unsigned(m_res(11 downto 0));
                            when C_KH_O_WB2   => c_wb2   <= unsigned(m_res(12 downto 0));
                            when C_KH_O_DCY   => c_dcy   <= unsigned(m_res(11 downto 0));
                            when C_KH_O_DTOP  => c_dtop  <= m_res(12 downto 0);
                            when C_KH_O_INVH  => c_invh  <= dv_q(19 downto 0);
                            when C_KH_O_INVT  => c_invt  <= dv_q(19 downto 0);
                            when C_KH_O_HON   => c_hon   <= not m_res(33);
                            when C_KH_O_TON   => c_ton   <= not m_res(33);
                            when C_KH_O_S2SW  => c_s2sw  <= unsigned(m_res(12 downto 0));
                            when C_KH_O_WXH   => c_wxh   <= unsigned(m_res(11 downto 0)) & '0';
                            when C_KH_O_HWBH  => c_hwbh  <= unsigned(m_res(10 downto 0));
                            when C_KH_O_SL1K  => c_sl1k  <= unsigned(m_res(7 downto 0));
                            when C_KH_O_SL2K  => c_sl2k  <= unsigned(m_res(7 downto 0));
                            when C_KH_O_DCXH  => c_dcxh  <= unsigned(m_res(10 downto 0));
                            when C_KH_O_RD2   => c_rd2   <= unsigned(m_res(21 downto 0)) & "00";
                            when C_KH_O_CDB   => c_cdb   <= unsigned(m_res(12 downto 0));
                            when C_KH_O_DB95  => c_db95  <= unsigned(m_res(7 downto 0));
                            when C_KH_O_SPG   => c_spg   <= unsigned(m_res(12 downto 0));
                            when C_KH_O_NB    => c_nb    <= unsigned(m_res(4 downto 0));
                            when C_KH_O_BX    => c_bx    <= unsigned(m_res(11 downto 0));
                            when C_KH_O_BYP   => c_byp   <= unsigned(m_res(10 downto 0));
                            when C_KH_O_BYS   => c_bys   <= unsigned(m_res(9 downto 0));
                            when C_KH_O_AB    => c_ab    <= unsigned(m_res(5 downto 0));
                            when others       => null;
                        end case;
                        m_st <= ST_DEC;
                    when others => null;                              -- ST_IDLE
                end case;
            end if;
        end if;
    end process p_fm;

    ---------------------------------------------------------------------------
    -- The per-line engine's serial multiplier: operands pre-muxed at its slot's
    -- phase 2, loaded at 3, steps at 4..19; |z_fb| loads the shift register, its
    -- sign joins z_neg
    ---------------------------------------------------------------------------
    p_mul : process(clk)
        variable v_hi : unsigned(20 downto 0);
        variable v_ab : signed(16 downto 0);
    begin
        if rising_edge(clk) then
            if pl_pre = '1' then
                z_neg <= '0';
                case to_integer(pl_slot) is
                    when 1  => z_fa <= resize(p_dy4, 20);          z_fb <= signed(resize(c_mm, 17));
                    when 2  => z_fa <= resize(p_v4, 20);           z_fb <= signed(resize(p_v4, 17));
                    when 3  => z_fa <= c_invh;                     z_fb <= resize(p_dyw2, 17);
                    when 4  => z_fa <= resize(p_t16(10 downto 3), 20); z_fb <= resize(p_dW, 17);
                    when 5  => z_fa <= resize(p_t16(10 downto 3), 20); z_fb <= resize(p_dB, 17);
                    when 6  => z_fa <= resize(c_s2sw, 20);         z_fb <= signed(resize(p_hw2, 17));
                    when 7  => z_fa <= resize(p_t16, 20);          z_fb <= to_signed(26, 17);
                    when 8  => z_fa <= resize(p_t16, 20);          z_fb <= to_signed(77, 17);
                    when 9  => z_fa <= c_invt;                     z_fb <= resize(p_ty2, 17);
                    when 11 => z_fa <= resize(p_dyd, 20);          z_fb <= signed(resize(p_dyd, 17));
                    when 12 => z_fa <= resize(c_cdb, 20);          z_fb <= resize(p_yy, 17);
                    when others => z_fa <= resize(c_spg, 20);      z_fb <= resize(p_ysh, 17);
                end case;
            end if;
            if pl_ld = '1' then
                f_acc <= (others => '0');
                v_ab := f_abs(z_fb);
                f_a <= z_fa; f_b <= unsigned(v_ab(15 downto 0)); z_sgn <= z_neg xor z_fb(16);
            elsif pl_run = '1' and f_geu(pl_ph, 4) = '1' and f_geu(pl_ph, 20) = '0' then
                if f_b(0) = '1' then v_hi := ('0' & f_acc(35 downto 16)) + ('0' & f_a);
                else v_hi := '0' & f_acc(35 downto 16); end if;
                f_acc <= v_hi & f_acc(15 downto 1);
                f_b <= '0' & f_b(15 downto 1);
            end if;
        end if;
    end process p_mul;

    ---------------------------------------------------------------------------
    -- Generated avid (parity-locked start 3/4 clocks after the source's avid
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
                g_cnt  <= to_unsigned(1, 12);
            elsif g_avid = '1' then
                g_cnt <= g_cnt + 1;
                if g_cnt = s_w or g_hsr = '1' then
                    g_avid <= '0';
                end if;
            end if;
        end if;
    end process p_gavid;
    g_start <= '1' when (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') else '0';

    ---------------------------------------------------------------------------
    -- Source side: oscillator (2-D triangle lattice, drifting, x 5/8) or camera
    -- luma ((Y >> 2) - 16), 8-pixel cell sums s8, one vertical one-pole per
    -- cell (m1 += (4 s8 - m1) >> 2; the first line of a field loads it).  The
    -- stored signal (units of 4) S = min(max(2 (32 mean - m1), 0), 3840):
    -- dark below the last field's mean, saturated 60 luma down; it may fall at
    -- most BYP and rise at most BYS per line against the line above's S (the
    -- bend's stretch side never reverses the bands); the first line stores it
    -- unlimited and into the top store.  The pixel stream reads the line
    -- above's S 1 + A cells ahead (the first line: the top store; clamped to
    -- the last cell; the last cell is never written back), limits it to +-BX of the
    -- previous cell, writes that back to S (the next update's reference) and
    -- feeds 4 X through two horizontal one-poles at 1/16, held 16 blank clocks,
    -- then loaded with cell 1 + A of this line's S (the vblank zone: the top
    -- store's).  Table index a = h2 >> 5: bend = (a kb) >> 7 quarter px added to
    -- the field (minus the core radius), element push P = 2 min((a kp) >> 9, 255).
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l  : unsigned(7 downto 0);
        variable v_s  : unsigned(7 downto 0);
        variable v_d  : signed(17 downto 0);
        variable v_e  : signed(17 downto 0);
        variable v_ca : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            if data_in.avid = '1' then
                s_ox <= s_ox + s_oxs;
            elsif s_avq = '1' then
                s_ox <= shift_left(resize(s_ot, 16), 7);
                s_oy <= s_oy + s_oys;
            end if;
            if s_zone = '1' then s_oy <= shift_left(resize(s_ot, 16), 6) + shift_left(resize(s_ot, 16), 5); end if;
            if s_zgo = '1' then s_ot <= s_ot + 1; end if;
            v_s := resize(f_tri7(s_ox(15 downto 8)), 8) + resize(f_tri7(s_oy(15 downto 8)), 8);
            s_osum <= shift_right(v_s, 1) + shift_right(v_s, 3);

            -- 1: sample; read addresses (stream: 1 + A cells ahead at a cell's first pixel, sampled at its third,
            -- limited at its fourth, written back at its fifth; update: the cell itself from its fourth; blank:
            -- cell 1 + A)
            if s_src = '1' then
                s_lin <= s_osum;
            else
                v_l := unsigned(data_in.y(9 downto 2));
                if v_l > 16 then s_lin <= v_l - 16; else s_lin <= (others => '0'); end if;
            end if;
            s_lav   <= data_in.avid;
            s_lc    <= s_wcol(2 downto 0);
            s_lcell <= s_wcol(10 downto 3);
            v_ca := resize(s_wcol(10 downto 3), 9) + resize(c_ab, 9);
            s_xl <= signed(resize(s_X, 13)) - signed(resize(c_bx, 13));
            s_xh <= resize(s_X, 13) + resize(c_bx, 13);
            s_stw <= '0';
            if data_in.avid = '1' then
                s_wcol <= s_wcol + 1;
                if s_wcol(2 downto 0) = "000" then
                    -- clamped to the last cell, which is never written back
                    if v_ca >= s_lastc then s_scv <= '0'; else s_scv <= '1'; end if;
                    if v_ca >= s_lastc then s_lb_ra <= s_lastc; else s_lb_ra <= v_ca(7 downto 0); end if;
                    s_sca <= v_ca(7 downto 0);
                elsif s_wcol(2 downto 0) = "011" then
                    s_lb_ra <= s_wcol(10 downto 3);
                end if;
                if s_wcol(2 downto 0) = "010" then
                    if s_first = '1' then s_sv <= unsigned(s_t_q(11 downto 0)); else s_sv <= unsigned(s_s_q(11 downto 0)); end if;
                end if;
                if s_wcol(2 downto 0) = "011" then
                    if signed(resize(s_sv, 13)) < s_xl then s_X <= unsigned(s_xl(11 downto 0));
                    elsif resize(s_sv, 13) > s_xh then s_X <= s_xh(11 downto 0);
                    else s_X <= s_sv; end if;
                    s_stw <= s_scv;
                end if;
            else
                s_wcol <= (others => '0');
                s_lb_ra <= resize(c_ab, 8);
                -- the blank load value: cell 1 + A of this line (the vblank zone: the top store's)
                if s_zone = '1' or s_shc = 15 then
                    if s_first = '1' then s_sv <= unsigned(s_t_q(11 downto 0)); else s_sv <= unsigned(s_s_q(11 downto 0)); end if;
                end if;
            end if;
            if s_zone = '1' then s_first <= '1';
            elsif s_avq = '1' and data_in.avid = '0' then s_first <= '0'; end if;
            -- 2: sum eight; at the eighth, take the cell's states (read from its fourth pixel) for the update
            s_f1 <= '0';
            if s_lav = '1' then
                if s_lc = 0 then s_acc <= resize(s_lin, 11); else s_acc <= s_acc + s_lin; end if;
                if s_lc = 7 then
                    s_sum8  <= s_acc + s_lin;
                    s_old1  <= unsigned(s_lb_q(12 downto 0));
                    s_olds  <= unsigned(s_s_q(11 downto 0));
                    s_fcell <= s_lcell;
                    s_ffirst <= s_first;
                    s_f1    <= '1';
                end if;
            end if;
            -- 3: m1 += (4 s8 - m1) >> 2 (units of 8 v; loaded on a field's first line)
            if s_ffirst = '1' then
                s_new1 <= s_sum8 & "00";
            else
                v_d := signed(resize(s_sum8 & "00", 18)) - signed(resize(s_old1, 18));
                v_d := signed(resize(s_old1, 18)) + shift_right(v_d, 2);
                s_new1 <= unsigned(v_d(12 downto 0));
            end if;
            s_wcell <= s_fcell;
            s_f2    <= s_f1;
            -- 4: write m1; field sum of m1 >> 5; 32 mean - m1, the y-limit window around S above
            if m_done = '1' then                          -- after the field program read it
                s_sum <= (others => '0');
            elsif s_f2 = '1' then
                s_sum <= s_sum + s_new1(12 downto 5);
            end if;
            s_cw  <= signed(resize(c_mean & "00000", 14)) - signed(resize(s_new1, 14));
            s_ylo <= signed(resize(s_olds, 13)) - signed(resize(c_byp, 13));
            s_yhi <= resize(s_olds, 13) + resize(c_bys, 13);
            s_f3 <= s_f2;
            -- 5: saturate S = min(max(2 cw, 0), 3840)
            if s_cw(13) = '1' then s_sat <= (others => '0');
            elsif f_ges(s_cw, 1920) = '1' then s_sat <= to_unsigned(3840, 12);
            else s_sat <= unsigned(s_cw(10 downto 0)) & '0'; end if;
            s_f4 <= s_f3;
            -- 6: y limit (the first line: unlimited); written to S (and the top store) at the next clock
            if s_ffirst = '0' and signed(resize(s_sat, 13)) < s_ylo then s_snew <= unsigned(s_ylo(11 downto 0));
            elsif s_ffirst = '0' and resize(s_sat, 13) > s_yhi then s_snew <= s_yhi(11 downto 0);
            else s_snew <= s_sat; end if;
            s_f5 <= s_f4;

            -- pixel stream (stream index t steps at source pixel t + 4): two horizontal one-poles on 4 X; after
            -- the line they hold 16 clocks, then load (with X) the line's cell 1 + A once (the vblank zone: the
            -- top store's)
            s_a1 <= s_avq; s_a2 <= s_a1; s_a3 <= s_a2;
            if s_a3 = '1' then
                s_shc <= (others => '0');
                v_e := signed(resize(s_X & "00", 18)) - signed(resize(s_hm1, 18));
                v_e := signed(resize(s_hm1, 18)) + shift_right(v_e, 4);
                s_hm1 <= unsigned(v_e(15 downto 0));
                v_e := signed(resize(s_hm1, 18)) - signed(resize(s_hm2, 18));
                v_e := signed(resize(s_hm2, 18)) + shift_right(v_e, 4);
                s_hm2 <= unsigned(v_e(15 downto 0));
            else
                if s_zone = '1' or s_shc = 16 then
                    s_hm1 <= resize(s_sv & "00", 16); s_hm2 <= resize(s_sv & "00", 16); s_X <= s_sv;
                end if;
                if s_shc /= 17 then s_shc <= s_shc + 1; end if;
            end if;
            -- a = h2 >> 5 (the table address); table; fabric copy; bend (stage 6) and push P (read at stage 11)
            s_da0 <= s_hm2(13 downto 5);
            s_da  <= s_da0;
            bt_f <= unsigned(bt_q(11 downto 0)); pt_f <= unsigned(pt_q);
            s_bend <= signed(resize(bt_f, 13));
            s_P <= signed(resize(pt_f & '0', 10));
            s_bc <= resize(s_bend, 18) - signed(resize(c_crho, 18));
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- Per-line engine: 14 slots of 24 clocks on the shared multiplier compute the
    -- NEXT line's values (started in the zone for line 0, and at each line
    -- start); the line registers take them at the line start
    ---------------------------------------------------------------------------
    p_pl : process(clk)
        variable v_p  : unsigned(35 downto 0);
        variable v_s  : unsigned(35 downto 0);
        variable v_y2 : signed(14 downto 0);
        variable v_dd : signed(12 downto 0);
        variable v_h  : signed(13 downto 0);
        variable v_z  : signed(7 downto 0);
        variable v_rm : unsigned(14 downto 0);
        variable v_tr : unsigned(14 downto 0);
        variable v_lw : unsigned(10 downto 0);
        variable v_pp : signed(9 downto 0);
        variable v_pu, v_pd : signed(9 downto 0);
        variable v_th : unsigned(15 downto 0);
        variable v_gt, v_lt : std_logic;
        variable v_hi : signed(9 downto 0);
        variable v_fw : unsigned(11 downto 0);
        variable v_fr : unsigned(12 downto 0);
    begin
        if rising_edge(clk) then
            if m_done = '1' then
                e_yn <= (others => '0');
            elsif g_start = '1' then
                e_yn <= e_yn + s_ys;
            end if;
            if m_done2 = '1' or g_start = '1' then pl_go <= '1'; else pl_go <= '0'; end if;

            if pl_go = '1' then
                pl_run <= '1'; pl_slot <= (others => '0'); pl_ph <= (others => '0');
                pl_y <= e_yn(18 downto 8);
            elsif pl_run = '1' then
                if pl_ph = 23 then
                    pl_ph <= (others => '0');
                    if pl_slot = 13 then pl_run <= '0'; end if;
                    pl_slot <= pl_slot + 1;
                else
                    pl_ph <= pl_ph + 1;
                end if;
            end if;
            if pl_run = '1' and pl_ph = 1 then pl_pre <= '1'; else pl_pre <= '0'; end if;
            pl_ld <= pl_pre;

            -- set-up terms of the line (settled long before their slots)
            v_y2   := signed(resize(pl_y & '1', 15));                          -- 2y + 1
            p_dy4  <= c_cy4 - resize(pl_y & "0000", 15);
            p_dyw2 <= resize(v_y2 - signed(resize(c_top2, 15)), 14);
            p_ty2  <= resize(v_y2 - signed(resize(c_wb2, 15)), 14);
            v_dd   := signed(resize(pl_y, 13)) - signed(resize(c_dcy, 13));
            v_dd   := f_abs(v_dd);
            p_dyd  <= unsigned(v_dd(11 downto 0));
            p_yy   <= signed(resize(pl_y, 14)) - resize(c_dtop, 14);
            p_ysh  <= signed(resize(pl_y, 12)) - to_signed(C_KH_SHY, 12);

            -- zebra phase at pixel 0 of this line: (zf - y) mod 44, stepped from the previous line
            if m_done1 = '1' then
                r_z <= c_zf; r_yp <= (others => '0');
            elsif pl_run = '1' and pl_slot = 0 and pl_ph = 1 then
                v_z := signed(resize(r_z, 8)) - signed(resize(pl_y(7 downto 0) - r_yp(7 downto 0), 8));
                if v_z(7) = '1' then v_z := v_z + to_signed(44, 8); end if;
                r_z <= unsigned(v_z(5 downto 0)); r_yp <= pl_y;
            end if;

            -- dome half-width: restoring square root of w2 (12 clocks from slot 11, phase 21)
            if pl_run = '1' and pl_slot = 11 and pl_ph = 21 then
                sq_v <= unsigned(p_w2(23 downto 0)); sq_rem <= (others => '0'); sq_root <= (others => '0');
                sq_n <= to_unsigned(12, 4);
            elsif sq_n /= 0 then
                v_rm := sq_rem(12 downto 0) & sq_v(23 downto 22);
                v_tr := resize(sq_root(11 downto 0) & "01", 15);
                if v_rm >= v_tr then
                    sq_rem <= v_rm - v_tr; sq_root <= sq_root(10 downto 0) & '1';
                else
                    sq_rem <= v_rm; sq_root <= sq_root(10 downto 0) & '0';
                end if;
                sq_v <= sq_v(21 downto 0) & "00";
                sq_n <= sq_n - 1;
            end if;

            -- window table reads (slot 3, phases 21 / 22): W | dW, then B | dB
            if pl_run = '1' and pl_slot = 3 and pl_ph = 21 then
                r_wt_a <= "000" & p_t16(15 downto 11);
            elsif pl_run = '1' and pl_slot = 3 and pl_ph = 22 then
                r_wt_a <= "010" & p_t16(15 downto 11);
            end if;
            r_wt_f <= r_wt_q;
            if pl_run = '1' and pl_slot = 4 and pl_ph = 0 then
                p_W <= unsigned(r_wt_f(9 downto 0)); p_dW <= signed(r_wt_f(15 downto 10));
            end if;
            if pl_run = '1' and pl_slot = 4 and pl_ph = 1 then
                p_B <= unsigned(r_wt_f(8 downto 0)); p_dB <= signed(r_wt_f(15 downto 9));
            end if;

            -- slat swell (slots 7, 8: neck / body slats from the window push): phase 19 clamps the push to
            -- -PD .. PU and moves the slat threshold by q << 8 (the slats grow / thin at their lower end)
            if pl_run = '1' and slot_sw(pl_slot) and pl_ph = 19 then
                if pl_slot(0) = '1' then
                    v_pu := to_signed(C_KH_PU1, 10); v_pd := to_signed(-C_KH_PD1, 10); v_th := to_unsigned(C_KH_SL1T, 16);
                    v_gt := f_ges(x_wle, C_KH_PU1 + 1); v_lt := not f_ges(x_wle, -C_KH_PD1);
                else
                    v_pu := to_signed(C_KH_PU2, 10); v_pd := to_signed(-C_KH_PD2, 10); v_th := to_unsigned(C_KH_SL2T, 16);
                    v_gt := f_ges(x_wle, C_KH_PU2 + 1); v_lt := not f_ges(x_wle, -C_KH_PD2);
                end if;
                if v_gt = '1' then v_pp := v_pu;
                elsif v_lt = '1' then v_pp := v_pd;
                else v_pp := x_wle; end if;
                v_hi := signed(resize(v_th(15 downto 8), 10)) + v_pp;
                p_thr <= unsigned(v_hi(7 downto 0)) & v_th(7 downto 0);
            end if;

            -- products (phase 20) and their follow-ups (21, 22)
            if pl_run = '1' then
                v_p := f_acc;
                if z_sgn = '1' then v_s := (not f_acc) + 1; else v_s := f_acc; end if;
                if pl_ph = 20 then
                    case to_integer(pl_slot) is
                        when 1  => p_v4 <= v_p(30 downto 15);
                        when 2  => r_T0 <= c_A + v_p(33 downto 2);
                        when 3  =>
                            p_t16 <= v_p(23 downto 8);
                            if c_hon = '1' and p_dyw2(13) = '0' and v_p(35 downto 24) = 0 then r_won <= '1';
                            else r_won <= '0'; end if;
                        when 4  => p_hw2  <= unsigned(signed(resize(p_W, 11)) + resize(signed(v_s(15 downto 8)), 11));
                        when 5  => p_base <= unsigned(signed(resize(p_B, 11)) + resize(signed(v_s(15 downto 8)), 11)) sll 1;
                        when 6  => p_hwb <= v_p(22 downto 12);
                        when 7 | 8 =>
                            if pl_slot(0) = '1' then p_ph <= v_p(17 downto 2) + to_unsigned(C_KH_SO1, 16);
                            else p_ph <= v_p(17 downto 2) + to_unsigned(C_KH_SO2, 16); end if;
                        when 9  =>
                            if c_ton = '1' and c_hon = '1' and p_ty2(13) = '0' then p_ton0 <= '1'; else p_ton0 <= '0'; end if;
                            if c_ton = '0' or c_hon = '0' or p_ty2(13) = '1' or v_p(35 downto 17) /= 0 then p_qt <= (others => '1');
                            else p_qt <= v_p(16 downto 9); end if;
                        when 11 => p_w2 <= signed(resize(c_rd2, 26)) - signed(resize(v_p(22 downto 0) & "00", 26));
                        when 12 => p_bph <= v_s(15 downto 0) - to_unsigned(C_KH_DBO mod 65536, 16);
                        when 13 => p_spf <= v_p(19 downto 12);
                        when others => null;
                    end case;
                elsif pl_ph = 21 then
                    -- the half-width floor (slot 6: window, from the window push; 12: dome, from the dome push)
                    if pl_slot(3) = '1' then v_fw := sq_root; v_pp := x_dle;
                    else v_fw := '0' & p_hwb; v_pp := x_wle; end if;
                    v_fr := f_floor(v_fw, v_pp);
                    case to_integer(pl_slot) is
                        when 6  => r_hw <= v_fr(11 downto 0);
                        when 7  =>
                            if f_geu(p_t16, 27525) = '0' and p_ph < p_thr then p_sl1 <= '1'; else p_sl1 <= '0'; end if;
                        when 8  =>
                            if f_geu(p_t16, 27525) = '1' and p_ph < p_thr then p_sl2 <= '1'; else p_sl2 <= '0'; end if;
                        when 9  => p_lim <= signed(resize(c_hwbh, 12)) - signed(resize(p_qt, 12));
                        when 12 =>
                            if f_geu(p_bph, C_KH_DBW) = '0' and p_yy > signed(resize(c_db95, 14)) then
                                r_ld <= to_unsigned(C_KH_YDB, 10);
                            else
                                r_ld <= to_unsigned(C_KH_YD, 10);
                            end if;
                            r_dw <= v_fr;
                            r_don <= not p_w2(25);
                        when 13 =>
                            if p_spf(7 downto 3) >= c_nb then p_bar <= c_nb - 1; else p_bar <= p_spf(7 downto 3); end if;
                        when others => null;
                    end case;
                elsif pl_ph = 22 then
                    case to_integer(pl_slot) is
                        when 8  =>
                            if p_sl1 = '1' then v_lw := resize(c_sl1k, 11);
                            elsif p_sl2 = '1' then v_lw := resize(c_sl2k, 11);
                            else v_lw := (others => '0'); end if;
                            r_lw <= p_base - v_lw;
                        when 9  =>
                            if p_ton0 = '1' and f_ges(p_lim, 1) = '1' then r_ton <= '1'; else r_ton <= '0'; end if;
                            r_lim <= unsigned(p_lim(10 downto 0));
                            r_qt <= p_qt;

                        when 13 =>
                            r_sp <= p_bar(2 downto 0) & p_spf(2 downto 0);
                            r_son <= not p_ysh(11);
                        when others => null;
                    end case;
                end if;
            end if;

            -- line registers
            if g_start = '1' then
                l_won <= r_won; l_hw <= r_hw; l_lw <= r_lw;
                l_ton <= r_ton; l_lim <= r_lim; l_qt <= r_qt;
                l_don <= r_don; l_dw <= r_dw; l_ld <= r_ld;
                l_son <= r_son; l_sp <= r_sp; l_z0 <= r_z;
                x_wle <= x_wlc; x_dle <= x_dlc;
            end if;
            if m_done = '1' then x_wle <= (others => '0'); x_dle <= (others => '0'); end if;
        end if;
    end process p_pl;

    ---------------------------------------------------------------------------
    -- Per-pixel accumulators: the arch DDA at stage 0 (loaded at the line start
    -- = pixel 0, stepped on the generated avid; D picks up J once, at the axis),
    -- the element coordinates at stage 10 (x, tooth column / phase, zebra phase)
    ---------------------------------------------------------------------------
    p_acc : process(clk)
        variable v_c : unsigned(6 downto 0);
        variable v_z : unsigned(5 downto 0);
    begin
        if rising_edge(clk) then
            if g_start = '1' then
                a_T <= r_T0; a_D <= c_D0; a_ge <= '0'; a_xr <= '0';
                if s_sd = '1' then a_X <= to_unsigned(480, 12); else a_X <= (others => '0'); end if;
            elsif g_avid = '1' then
                a_T <= a_T + unsigned(resize(a_D, 32));
                if a_ge = '1' and a_xr = '0' then
                    a_D <= a_D + signed(c_DDJ);
                else
                    a_D <= a_D + signed(resize(c_DD, 24));
                end if;
                a_xr <= a_xr or a_ge;
                if a_X >= c_axc2 then a_ge <= '1'; else a_ge <= '0'; end if;
                a_X <= a_X + s_xs;
            end if;

            if s_gs_sr(9) = '1' then
                if s_sd = '1' then b_X <= to_unsigned(480, 12); else b_X <= (others => '0'); end if;
                b_cph <= c_cph0; b_col <= resize(c_col0, 8); b_z <= l_z0; b_cs <= '1';
            elsif s_gav_sr(9) = '1' then
                b_X <= b_X + s_xs;
                v_c := b_cph + s_xs;
                if f_geu(v_c, 96) = '1' then b_cph <= v_c - 96; b_col <= b_col + 1; b_cs <= '1';
                else b_cph <= v_c; b_cs <= '0'; end if;
                v_z := b_z + s_xs;
                if f_geu(v_z, 44) = '1' then b_z <= v_z - 44; else b_z <= v_z; end if;
            end if;
        end if;
    end process p_acc;

    ---------------------------------------------------------------------------
    -- Pixel path: the field index (stages 1..17), the palette (18..20), compose
    -- (21); the element path (stages 11..17) beside it
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_n  : unsigned(15 downto 0);
        variable v_ip : unsigned(9 downto 0);
        variable v_i  : unsigned(7 downto 0);
        variable v_q  : unsigned(6 downto 0);
        variable v_ad : unsigned(8 downto 0);
        variable v_x  : signed(13 downto 0);
        variable v_cp : signed(7 downto 0);
        variable v_lp : signed(9 downto 0);
        variable v_jk : signed(4 downto 0);
        variable v_gd : unsigned(9 downto 0);
        variable v_ge : unsigned(10 downto 0);
        variable v_kc : unsigned(5 downto 0);
    begin
        if rising_edge(clk) then
            -- 1: normalising shift j (leading pair of T)
            p1_T <= a_T;
            if a_T(31 downto 30) /= "00" then p1_j <= to_unsigned(8, 4);
            elsif a_T(29 downto 28) /= "00" then p1_j <= to_unsigned(7, 4);
            elsif a_T(27 downto 26) /= "00" then p1_j <= to_unsigned(6, 4);
            elsif a_T(25 downto 24) /= "00" then p1_j <= to_unsigned(5, 4);
            elsif a_T(23 downto 22) /= "00" then p1_j <= to_unsigned(4, 4);
            elsif a_T(21 downto 20) /= "00" then p1_j <= to_unsigned(3, 4);
            else p1_j <= to_unsigned(2, 4); end if;
            -- 2: N = T >> 2j (16 bits): root ROM address N >> 6, interpolation d = N & 63
            case to_integer(p1_j) is
                when 8      => v_n := p1_T(31 downto 16);
                when 7      => v_n := p1_T(29 downto 14);
                when 6      => v_n := p1_T(27 downto 12);
                when 5      => v_n := p1_T(25 downto 10);
                when 4      => v_n := p1_T(23 downto 8);
                when 3      => v_n := p1_T(21 downto 6);
                when others => v_n := p1_T(19 downto 4);
            end case;
            r_sq_a <= v_n(15 downto 6);
            p2_d   <= v_n(5 downto 0);
            v_jk := signed('0' & p1_j) + resize(c_kk, 5);
            p2_jk  <= unsigned(v_jk(3 downto 0));
            -- 3: ROM; 4: fabric copy
            p3_d <= p2_d; p3_jk <= p2_jk;
            p4_sq <= r_sq_q; p4_d <= p3_d; p4_jk <= p3_jk;
            -- 5: d x slope (8 + sl')
            v_ip := resize(p4_d * unsigned(p4_sq(15 downto 12)), 10) + shift_left(resize(p4_d, 10), 3);
            p5_ip <= v_ip; p5_root <= unsigned(p4_sq(11 downto 0)); p5_jk <= p4_jk;
            -- 6: R12 = root + (d x slope) >> 8
            p6_r12 <= resize(p5_root, 13) + resize(p5_ip(9 downto 8), 13);
            p6_jk <= p5_jk;
            -- 7: R4 = R12 << (j + kk - 6) (quarter px)
            case to_integer(p6_jk) is
                when 9      => p7_r4 <= resize(p6_r12, 16) sll 3;
                when 8      => p7_r4 <= resize(p6_r12, 16) sll 2;
                when 7      => p7_r4 <= resize(p6_r12, 16) sll 1;
                when 6      => p7_r4 <= resize(p6_r12, 16);
                when 5      => p7_r4 <= resize(p6_r12(12 downto 1), 16);
                when 4      => p7_r4 <= resize(p6_r12(12 downto 2), 16);
                when 3      => p7_r4 <= resize(p6_r12(12 downto 3), 16);
                when 2      => p7_r4 <= resize(p6_r12(12 downto 4), 16);
                when 1      => p7_r4 <= resize(p6_r12(12 downto 5), 16);
                when others => p7_r4 <= resize(p6_r12(12 downto 6), 16);
            end case;
            -- 8: f4 = R4 - crho + bend
            p8_f4 <= signed(resize(p7_r4, 18)) + s_bc;
            -- 9: warp ROM address f + 64 px; region flags; linear phase partial sum
            r_wp_a <= unsigned(p8_f4(11 downto 2)) + to_unsigned(64, 10);
            p9_lo <= not f_ges(p8_f4, -256);
            p9_hi <= f_ges(p8_f4, 3840);
            p9_rb <= not f_ges(p8_f4, 4 * C_KH_FB);
            p9_s1 <= unsigned(p8_f4(8 downto 0)) + unsigned(p8_f4(10 downto 2));
            p9_f3 <= unsigned(p8_f4(11 downto 3));
            -- 10: ROM; linear phase sum
            p10_s <= p9_s1 + p9_f3;
            p10_lo <= p9_lo; p10_hi <= p9_hi; p10_rb <= p9_rb;
            -- 11: fabric copy; lin = 1.375 f / 4 (mod 128)
            p11_w <= r_wp_q; p11_lin <= p10_s(8 downto 2);
            p11_lo <= p10_lo; p11_hi <= p10_hi; p11_rb <= p10_rb;
            -- 12: field index (generic phase 0..127, ramp 128..190)
            if s_s7 = '1' and p11_rb = '1' then
                p12_idx <= '0' & (p11_lin + to_unsigned(C_KH_KB, 7));
            elsif p11_lo = '1' then
                p12_idx <= to_unsigned(128, 8);
            elsif p11_hi = '1' then
                p12_idx <= '0' & (p11_lin + to_unsigned(C_KH_KC, 7));
            else
                p12_idx <= p11_w;
            end if;
            -- 13: palette LFO, equaliser address
            v_q := p12_idx(6 downto 0) + unsigned(c_off);
            r_dl_a <= v_q; p13_q <= v_q; p13_idx <= p12_idx;
            -- 14: ROM; 15: fabric copy
            p14_q <= p13_q; p14_idx <= p13_idx;
            p15_dq <= r_dl_q; p15_q <= p14_q; p15_idx <= p14_idx;
            -- 16: equalising shift alpha |delta| / 16
            p16_adj <= resize(shift_right(c_alpha * unsigned(p15_dq(4 downto 0)), 4), 5);
            p16_neg <= p15_dq(7); p16_q <= p15_q; p16_idx <= p15_idx;
            -- 17: final field index
            if p16_idx(7) = '0' then
                if p16_neg = '1' then v_q := p16_q - p16_adj; else v_q := p16_q + p16_adj; end if;
                p17_fidx <= '0' & v_q;
            else
                p17_fidx <= p16_idx;
            end if;

            -- element path. 11: extents
            v_x := signed(resize(b_X, 14));
            -- one's-complement distances from the window axis and the dome centre: |d|' < hw is exactly
            -- axis - hw <= x < axis + hw
            -- (the camera push P latched at the first pixel at / right of the window axis and the dome centre)
            v_x := signed(resize(b_X, 14)) - signed(resize(c_wxh, 14));
            if s_gs_sr(9) = '1' then x_warm <= '1';
            elsif s_gav_sr(9) = '1' and x_warm = '1' and v_x(13) = '0' then x_warm <= '0'; x_wlc <= s_P; end if;
            if v_x(13) = '1' then v_x := not v_x; end if;
            q11_aw <= unsigned(v_x(11 downto 0));
            v_x := signed(resize(b_X, 14)) - signed(resize(c_dcxh, 14));
            if s_gs_sr(9) = '1' then x_darm <= '1';
            elsif s_gav_sr(9) = '1' and x_darm = '1' and v_x(13) = '0' then x_darm <= '0'; x_dlc <= s_P; end if;
            if m_done = '1' then x_wlc <= (others => '0'); x_dlc <= (others => '0'); end if;
            if v_x(13) = '1' then v_x := not v_x; end if;
            q11_ad <= unsigned(v_x(11 downto 0));
            -- shelves' inner ends pushed by P (each tooth column holds P / 2 lines from its first pixel, at stage 13)
            q11_xm <= signed(resize(b_X, 14)) - resize(s_P, 14);
            q11_xp <= signed(resize(b_X, 14)) + resize(s_P, 14);
            q11_cs <= b_cs;
            r_hl_a <= b_col;
            v_cp := signed(resize(b_cph, 8)) - to_signed(48, 8);
            v_cp := f_abs(v_cp);
            q11_a <= unsigned(v_cp(5 downto 0));
            q11_zeb <= not f_geu(b_z, 22);
            -- 12: ROM (tooth length); tip distance
            if q11_a >= 16 then q12_d <= q11_a - 16; else q12_d <= (others => '0'); end if;
            if l_won = '1' and q11_aw < l_hw then q12_win <= '1'; else q12_win <= '0'; end if;
            if l_ton = '1' and q11_aw < l_lim then q12_tx <= '1'; else q12_tx <= '0'; end if;
            if l_don = '1' and resize(q11_ad, 13) < l_dw then q12_dome <= '1'; else q12_dome <= '0'; end if;
            if l_son = '1' and (q11_xm < signed(resize(c_slh, 14)) or q11_xp >= signed(resize(c_srh, 14))) then
                q12_shx <= '1';
            else
                q12_shx <= '0';
            end if;
            q12_zeb <= q11_zeb; q12_cs <= q11_cs;
            -- 13: fabric copy; tip = 3 d / 4
            q13_L <= r_hl_q;
            q13_tip <= resize(shift_right(resize(q12_d, 8) + shift_left(resize(q12_d, 8), 1), 2), 5);
            q13_win <= q12_win; q13_tx <= q12_tx; q13_dome <= q12_dome; q13_shx <= q12_shx;
            q13_zeb <= q12_zeb;
            if q12_cs = '1' then q13_tp <= resize(shift_right(s_P, 1), 9); end if;
            -- 14: the column's length + its push, clamped to 16 .. 254 (a column without a tooth stays at 0); depth
            -- + tip distance
            v_lp := signed(resize(q13_L, 10)) + resize(q13_tp, 10);
            if q13_L = 0 then q14_lc <= (others => '0');
            elsif f_ges(v_lp, C_KH_FLT) = '0' then q14_lc <= to_unsigned(C_KH_FLT, 8);
            elsif f_ges(v_lp, 255) = '1' then q14_lc <= to_unsigned(254, 8);
            else q14_lc <= unsigned(v_lp(7 downto 0)); end if;
            q14_qtt <= resize(l_qt, 9) + resize(q13_tip, 9);
            q14_win <= q13_win; q14_tx <= q13_tx; q14_dome <= q13_dome; q14_shx <= q13_shx;
            q14_zeb <= q13_zeb;
            -- 15: teeth
            if q14_tx = '1' and q14_qtt < resize(q14_lc, 9) then q15_teeth <= '1'; else q15_teeth <= '0'; end if;
            q15_win <= q14_win; q15_dome <= q14_dome; q15_shx <= q14_shx; q15_zeb <= q14_zeb;
            -- 16: grey; priorities
            if q15_win = '1' then q16_g <= resize(l_lw, 10); else q16_g <= l_ld; end if;
            q16_teeth <= q15_teeth; q16_zeb <= q15_zeb;
            q16_isg <= q15_teeth or q15_win or (q15_dome and not q15_shx);
            q16_shelf <= q15_shx;
            -- 17: grey
            if q16_teeth = '1' then
                if q16_zeb = '1' then q17_grey <= to_unsigned(C_KH_YT, 10); else q17_grey <= to_unsigned(C_KH_YB, 10); end if;
            else
                q17_grey <= q16_g;
            end if;
            q17_isg <= q16_isg; q17_shelf <= q16_shelf;

            -- 18: palette address (S8 tints the greys through the band cycle)
            if s_s8 = '1' and q17_isg = '1' then
                v_ad := "00" & (q17_grey(9 downto 3) + c_offm8);
            elsif q17_shelf = '1' then
                v_ad := "011" & l_sp;
            else
                v_ad := '0' & p17_fidx;
            end if;
            r_pal_a <= s_pal & v_ad(7 downto 0);                      -- K5 step 1 (Neon): the second bank
            p18_isg <= q17_isg and not s_s8; p18_grey <= q17_grey;
            -- K5 shared steps 2..9 (v0.3.0): C_KPAL address = slot (step mod 8) & warm & band, keyed on the same
            -- palette index (keyhole.py KQ / KR / KS: the photo's bands in their order on the shared ramps, the
            -- core the lightest colour, its rim down the warm ramp, the shelf bars); plain greys (S8 Mono) by
            -- their luma on the warm ramp (band = 1.25 (Y - 64) / 32, as yolk).  Read beside the palette ROM.
            if f_geu(q17_grey, 65) = '1' then v_gd := q17_grey - 64; else v_gd := (others => '0'); end if;
            v_ge := resize(v_gd, 11) + resize(v_gd(9 downto 2), 11);
            if s_s8 = '0' and q17_isg = '1' then
                if v_ge(10) = '1' then v_kc := "111111"; else v_kc := '1' & v_ge(9 downto 5); end if;
            elsif v_ad(7) = '0' then
                v_kc := unsigned(C_KH_KQ(to_integer(v_ad(6 downto 2))));
            elsif v_ad(6) = '0' then
                v_kc := unsigned(C_KH_KR(to_integer(v_ad(5 downto 2))));
            else
                v_kc := unsigned(C_KH_KS(to_integer(v_ad(5 downto 3))));
            end if;
            kp_a <= s_pali(2 downto 0) & v_kc;
            -- 19: ROM; 20: fabric copy
            p19_isg <= p18_isg; p19_grey <= p18_grey;
            p20_pal <= r_pal_q(29 downto 0); p20_isg <= p19_isg; p20_grey <= p19_grey;
            kp_f <= kp_q;
            -- 21: compose; neutral black outside the generated avid (every ink and grey lies in 64 .. 732); a
            -- shared K5 step takes its C_KPAL colour (Y / 16, U / 32, V / 32) for every pixel
            if s_gav_sr(19) = '0' then
                s_y10 <= to_unsigned(64, 10); s_u10 <= to_unsigned(512, 10); s_v10 <= to_unsigned(512, 10);
            elsif s_kpon = '1' then
                s_y10 <= unsigned(kp_f(15 downto 10)) & "0000";
                s_u10 <= unsigned(kp_f(9 downto 5)) & "00000";
                s_v10 <= unsigned(kp_f(4 downto 0)) & "00000";
            elsif p20_isg = '1' then
                s_y10 <= p20_grey; s_u10 <= to_unsigned(512, 10); s_v10 <= to_unsigned(512, 10);
            else
                s_y10 <= unsigned(p20_pal(9 downto 0));
                s_u10 <= unsigned(p20_pal(19 downto 10));
                s_v10 <= unsigned(p20_pal(29 downto 20));
            end if;
            s_bxh <= s_bxh(6 downto 0) & s_gav_sr(19);
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- Output conditioning: chroma [1 2 2 2 2 2 2 2 1]/16 (two adjacent 8-sums),
    -- luma [1 2 1]/4, luma x 13/16, the blanking gate.  The running sums snap
    -- back to neutral once 8 blank samples are in, so a glitched sample can't
    -- offset the chroma for good.
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_sc : unsigned(14 downto 0);
        variable v_sy : unsigned(11 downto 0);
        variable v_dl : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            if s_bxh = "00000000" then
                s_boxu <= to_unsigned(4096, 14); s_boxv <= to_unsigned(4096, 14);
            else
                s_boxu <= s_boxu + s_u10 - s_csu8;
                s_boxv <= s_boxv + s_v10 - s_csv8;
            end if;
            s_boxud <= s_boxu; s_boxvd <= s_boxv;
            v_sc := resize(s_boxu, 15) + s_boxud; s_u16 <= v_sc(13 downto 4);
            v_sc := resize(s_boxv, 15) + s_boxvd; s_v16 <= v_sc(13 downto 4);
            s_y11 <= s_y10;
            s_y12 <= s_y11; s_y13 <= s_y12; s_y14 <= s_y13; s_y15 <= s_y14; s_y16x <= s_y15;
            v_sy := resize(s_y14, 12) + shift_left(resize(s_y15, 12), 1) + resize(s_y16x, 12);
            s_yf <= v_sy(11 downto 2);
            -- luma toward black (x 13/16); blanking gate
            if f_geu(s_yf, 65) = '1' then v_dl := s_yf - 64; else v_dl := (others => '0'); end if;
            if s_gav_sr(26) = '1' then
                s_yo <= s_yf - shift_right(v_dl, 3) - shift_right(v_dl, 4);
                s_uo <= s_u16; s_vo <= s_v16;
            else
                s_yo <= to_unsigned(64, 10); s_uo <= to_unsigned(512, 10); s_vo <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s_yo);
    data_out.u       <= std_logic_vector(s_uo);
    data_out.v       <= std_logic_vector(s_vo);
    data_out.hsync_n <= s_hsync_sr(C_LAT - 1);
    data_out.vsync_n <= s_vsync_sr(C_LAT - 1);
    data_out.field_n <= s_field_sr(C_LAT - 1);
    data_out.avid    <= s_gav_sr(C_LAT - 1);

end architecture keyhole;
