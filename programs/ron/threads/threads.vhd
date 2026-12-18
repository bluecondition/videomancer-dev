-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Threads
-- Author:              czartroniks
--
-- Strands of light hang down the screen wherever the picture is bright. One
-- stored line holds the light as a strength and a phase for every pixel. Weak
-- light fades on every scan line, so camera noise never grows into anything;
-- strong light feeds itself, up to a cap, and holds down the light around it,
-- so it lives only as thin separate strands. A strand is lit at a fixed seed
-- pixel when the picture there is bright enough to keep it. The stronger a
-- strand, the faster its phase turns, and the phase is drawn as hue: each
-- strand is a string of rainbow beads. No frame memory.
--
-- Engine (cN = N clocks after the generated avid, which is 4 after data_in):
--   line     r_w: R & I per pixel, 16-bit signed, unit strength 4096; read c1
--   strength larger half + max(smaller / 2 - larger / 8, 0)          c3 .. c6
--            its leading-one place and the six bits below it         c7 .. c8
--   pull     angle = about K x strength^2: 512 (place - 8) + 8 x bits + Pull,
--            then (256 + low byte) shifted by the rest               c13 .. c14
--   turn     back by that angle, seven shift-and-add steps; their gain
--            (1.16442) is taken out by the gain multiply             c15 .. c21
--   gain     x wq / 1024, wq = 880 + F (picture - bleach + cap) - crowd,
--            held to 512 .. 1023                                     c22 .. c24
--              picture  -clip(-(level x Camera >> 10) + floor, 6, Hang)
--              bleach   strong light gains: clip(a5 - 32, 0, 40)
--              cap      clip(a5 - 160, 0, 127)       (a5 = strength >> 5)
--              crowd    strength summed over the 24 / 16 / 12 pixels around
--   seed     at seed pixels (a step counter under Density), where the picture
--            is bright enough and the light is small: + the seed vector  c24
--   spread   one symmetric step at reach 1, 2 or 4 (as Etalon)       c25 .. c45
--   soften   R += lap(R) >> n ; I += lap(I) >> n  (reach 1)          c46 .. c49
--   store    c50; a field's first line stores no light
--   display  the line as read: strength -> ROM (luma, chroma scale); the two
--            halves over the strength -> the two chroma             c13 .. c19
--   output   [1 2 1] on Y, [1 2 2 2 2 2 2 2 1] on U and V            c20 .. c28
-- Every shift right rounds to nearest unless it says floor.
--
-- Latency: 32 clocks in every mode. processing_delay_clks = 32.
--
-- Register map:
--   registers_in(0)    K1 Density   how many seed pixels: a few strands .. a full curtain
--   registers_in(1)    K2 Floor     how bright the picture must be to light a strand
--   registers_in(2)    K3 Spread    how far the light walks sideways: hair-thin .. broad
--   registers_in(3)    K4 Hang      how far a strand hangs below what lit it
--   registers_in(4)    K5 Flow      the seeds' phase turns: the colours run along the strands
--   registers_in(5)    K6 Camera    camera strength (0 = every strand lit)
--   registers_in(6)(0) S7  Colour   Colour / White
--   registers_in(6)(1) S8  Seeds    Scatter / Even
--   registers_in(6)(2) S9  Fed by   Bright / Dark
--   registers_in(6)(3) S10 Drift    Still / Slide (the seeds walk sideways)
--   registers_in(6)(4) S11 Source   Video / Osc
--   registers_in(7)    P12 Pull     long washes of colour .. fine beads
--   registers_in(8)    timing ID (3 downto 0)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture threads of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 32;

    constant C_N_S : natural := 28;    -- sync ring: t1 -> t30
    constant C_N_R : natural := 10;    -- the light as read, on its way to the rotator and the display: c2 -> c14
    constant C_W   : natural := 16;    -- width of a half inside the chain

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

    -- a + (t + b), or a - (t + b) when sub = '1', in one carry chain. t is a value already shifted right
    -- and b the bit just below the cut, so t + b is the shift rounded to nearest.
    function f_adr(a : signed; t : signed; b : std_logic; sub : std_logic) return signed is
        constant n : natural := a'length;
        variable a1, x, s : signed(n downto 0);
    begin
        x  := resize(t, n) & b;
        if sub = '1' then
            x := not x;
        end if;
        a1 := a & '1';
        s  := a1 + x;
        return s(n downto 1);
    end function;

    type t_atan is array (1 to 7) of integer;
    constant C_ATAN : t_atan := (1209, 639, 324, 163, 81, 41, 20);    -- 14 bits a turn

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_wave is array (0 to 2047) of std_logic_vector(31 downto 0);
    type t_r16  is array (0 to 255) of std_logic_vector(15 downto 0);
    type t_r32  is array (0 to 255) of std_logic_vector(31 downto 0);

    signal r_w  : t_wave := (others => (others => '0'));   -- the light: R & I
    signal r_rs : t_r16  := (others => (others => '0'));   -- syncs alignment
    signal r_dd : t_r32  := (others => (others => '0'));   -- the light as read, twelve clocks on
    signal r_s0 : t_r16  := (others => (others => '0'));   -- spread: the half that waits, six clocks on
    signal r_s1 : t_r16  := (others => (others => '0'));
    signal r_s2 : t_r16  := (others => (others => '0'));
    signal r_ih : t_r16  := (others => (others => '0'));   -- strength, a box width on

    signal s_wq   : std_logic_vector(31 downto 0) := (others => '0');
    signal s_ddq  : std_logic_vector(31 downto 0) := (others => '0');
    signal s_rs_q : std_logic_vector(15 downto 0) := (others => '0');
    signal s_romq : std_logic_vector(15 downto 0) := (others => '0');
    signal s_sq0, s_sq1, s_sq2 : std_logic_vector(15 downto 0) := (others => '0');
    signal s_ihq  : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_w  : signal is true;
    attribute no_rw_check of r_rs : signal is true;
    attribute no_rw_check of r_dd : signal is true;
    attribute no_rw_check of r_s0 : signal is true;
    attribute no_rw_check of r_s1 : signal is true;
    attribute no_rw_check of r_s2 : signal is true;
    attribute no_rw_check of r_ih : signal is true;

    -- display ROM: address = (place of the leading one - 6) & five bits below it;
    -- word = (64 + luma) / 2 (9 bits) & chroma scale (7 bits). Generated by .threads_work/gen.py.
    -- ROM BEGIN
    constant C_ROM : t_r16 := (
        x"1B80", x"1E80", x"1E80", x"1E80", x"1F00", x"1F00", x"1F00", x"1F00",
        x"1F00", x"1F00", x"1F80", x"1F80", x"1F80", x"1F80", x"1F80", x"1F80",
        x"1F80", x"2000", x"2000", x"2000", x"2000", x"2000", x"2000", x"2000",
        x"2000", x"2080", x"2080", x"2080", x"2080", x"2080", x"2080", x"2080",
        x"2104", x"2104", x"2104", x"2104", x"2184", x"2184", x"2184", x"2184",
        x"2204", x"2204", x"2204", x"2204", x"2284", x"2284", x"2284", x"2284",
        x"2304", x"2304", x"2304", x"2304", x"2384", x"2384", x"2384", x"2383",
        x"2403", x"2403", x"2403", x"2403", x"2483", x"2483", x"2483", x"2483",
        x"2507", x"2507", x"2587", x"2587", x"2587", x"2607", x"2607", x"2687",
        x"2686", x"2706", x"2706", x"2786", x"2786", x"2786", x"2806", x"2806",
        x"2886", x"2886", x"2906", x"2906", x"2906", x"2986", x"2986", x"2A06",
        x"2A06", x"2A06", x"2A86", x"2A86", x"2B06", x"2B06", x"2B06", x"2B86",
        x"2B8C", x"2C0C", x"2C8C", x"2D0C", x"2D8C", x"2D8B", x"2E0B", x"2E8B",
        x"2F0B", x"2F8B", x"2F8B", x"300B", x"308B", x"310B", x"310B", x"318B",
        x"320B", x"328B", x"328B", x"330B", x"338B", x"338B", x"340B", x"348B",
        x"350B", x"350B", x"358A", x"360A", x"360A", x"368A", x"370A", x"378A",
        x"3815", x"3894", x"3914", x"3A14", x"3A94", x"3B94", x"3C14", x"3C94",
        x"3D94", x"3E14", x"3E93", x"3F93", x"4013", x"4093", x"4113", x"4213",
        x"4293", x"4313", x"4413", x"4493", x"4513", x"4593", x"4693", x"4712",
        x"4792", x"4812", x"4912", x"4992", x"4A12", x"4A92", x"4B92", x"4C12",
        x"4D24", x"4E24", x"4FA3", x"50A3", x"51A3", x"5323", x"5423", x"5522",
        x"56A2", x"57A2", x"58A2", x"5A22", x"5B22", x"5C21", x"5DA1", x"5EA1",
        x"5FA1", x"60A1", x"6221", x"6321", x"6421", x"6520", x"6620", x"67A0",
        x"68A0", x"69A0", x"6AA0", x"6BA0", x"6CA0", x"6E1F", x"6F1F", x"701F",
        x"71BE", x"73BE", x"75BE", x"783D", x"7A3D", x"7C3D", x"7E3C", x"803C",
        x"823C", x"843B", x"863B", x"883B", x"8A3A", x"8C3A", x"8E3A", x"903A",
        x"9239", x"9439", x"9639", x"9839", x"99B9", x"9BB8", x"9DB8", x"9FB8",
        x"A1B8", x"A3B8", x"A4B7", x"A536", x"A5B5", x"A634", x"A6B4", x"A733",
        x"A863", x"A8E0", x"A9DD", x"AADB", x"ABD8", x"ACD6", x"ADD4", x"AED2",
        x"AF50", x"B04E", x"B14C", x"B24A", x"B348", x"B447", x"B545", x"B5C4",
        x"B6C3", x"B7C1", x"B8C0", x"B9BF", x"BA3D", x"BB3C", x"BC3B", x"BD3A",
        x"BE39", x"BF38", x"BFB7", x"C036", x"C035", x"C034", x"C034", x"C033");
    -- ROM END

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid     : std_logic_vector(3 downto 0) := (others => '0');
    signal s_tc      : unsigned(2 downto 0) := (others => '0');   -- 1080p 1080i 720p 576p 576i 480p 480i
    signal s_slow    : std_logic := '0';
    signal s_wm1     : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_vstep_x : unsigned(2 downto 0) := (others => '0');
    signal s_vstep_y : unsigned(11 downto 0) := (others => '0');
    signal s_soff    : unsigned(1 downto 0) := "10";
    signal s_lko     : unsigned(9 downto 0) := (others => '0');
    signal s_fsh     : unsigned(1 downto 0) := "00";
    signal s_f15     : std_logic := '0';
    signal s_sd      : std_logic := '0';
    signal s_sft     : unsigned(1 downto 0) := "01";              -- soften 1/8, 1/16, 1/32
    signal s_bwo     : unsigned(4 downto 0) := to_unsigned(22, 5);
    signal s_bdl     : unsigned(1 downto 0) := "00";
    signal s_ish     : unsigned(1 downto 0) := "11";              -- crowd >> 2 .. 5
    signal s_cb      : unsigned(10 downto 0) := to_unsigned(920, 11);

    ---------------------------------------------------------------------------
    -- Generated avid (parity-locked start, fixed-width end): aurora / cubist
    ---------------------------------------------------------------------------
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt  : unsigned(10 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Input side
    ---------------------------------------------------------------------------
    type t_y is array (natural range <>) of unsigned(9 downto 0);
    signal s_yq   : t_y(1 to 5) := (others => (others => '0'));
    signal s_sy1, s_syo : std_logic_vector(2 downto 0) := (others => '0');
    signal s_av   : std_logic_vector(50 downto 1) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';
    signal s_first : std_logic := '1';
    signal s_vx   : unsigned(12 downto 0) := (others => '0');
    signal s_vy   : unsigned(18 downto 0) := (others => '0');
    signal s_o1, s_o2 : unsigned(11 downto 0) := (others => '0');
    signal s_osc  : unsigned(9 downto 0) := (others => '0');
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal s_fc   : unsigned(9 downto 0) := (others => '0');

    -- level -> the picture's loss
    signal s_yb, s_yd : unsigned(9 downto 0) := (others => '0');
    signal s_p1, s_p1a, s_p1b : unsigned(10 downto 0) := (others => '0');
    signal s_p2   : unsigned(11 downto 0) := (others => '0');
    type t_p2d is array (1 to 4) of unsigned(11 downto 0);
    signal s_p2d  : t_p2d := (others => (others => '0'));
    signal s_p3   : unsigned(12 downto 0) := (others => '0');
    signal s_lv   : unsigned(9 downto 0) := (others => '0');
    signal s_ml, s_mh : signed(14 downto 0) := (others => '0');
    signal s_ps   : unsigned(18 downto 0) := (others => '0');
    signal s_ng0  : signed(9 downto 0) := (others => '0');
    signal s_n1   : unsigned(6 downto 0) := (others => '0');
    signal s_iok  : std_logic := '0';
    signal s_iokd : std_logic_vector(5 downto 1) := (others => '0');
    signal s_nf   : unsigned(8 downto 0) := (others => '0');
    signal s_gg   : unsigned(10 downto 0) := (others => '0');

    -- the line
    signal s_ra, s_wa : unsigned(10 downto 0) := (others => '0');
    signal s_wd   : std_logic_vector(31 downto 0) := (others => '0');
    signal s_wr, s_wi : signed(15 downto 0) := (others => '0');

    -- strength, place, pull
    signal s_ar, s_ai, s_m, s_n, s_md : unsigned(15 downto 0) := (others => '0');
    signal s_dlt  : unsigned(14 downto 0) := (others => '0');
    signal s_amp, s_a7 : unsigned(16 downto 0) := (others => '0');
    signal s_pos  : unsigned(3 downto 0) := (others => '0');
    type t_pd is array (8 to 12) of unsigned(3 downto 0);
    signal s_pd   : t_pd := (others => (others => '0'));
    type t_m6 is array (8 to 12) of unsigned(5 downto 0);
    signal s_m6   : t_m6 := (others => (others => '0'));
    signal s_ss   : signed(13 downto 0) := (others => '0');
    signal s_kz   : std_logic := '1';
    signal s_ang  : unsigned(10 downto 0) := (others => '0');
    type t_td is array (13 to 18) of unsigned(6 downto 0);
    signal s_t40  : t_td := (others => (others => '0'));
    signal s_tf   : unsigned(8 downto 0) := (others => '0');
    signal s_bb   : signed(11 downto 0) := (others => '0');
    signal s_wqq  : unsigned(9 downto 0) := to_unsigned(880, 10);

    -- crowd: the strength boxed
    type t_a6 is array (0 to 6) of unsigned(5 downto 0);
    signal s_a6   : t_a6 := (others => (others => '0'));
    signal s_ih2  : unsigned(5 downto 0) := (others => '0');
    signal s_df   : signed(6 downto 0) := (others => '0');
    signal s_sum  : unsigned(10 downto 0) := (others => '0');
    signal s_inh  : unsigned(9 downto 0) := (others => '0');

    -- turn
    subtype t_h is signed(C_W - 1 downto 0);
    type t_ha is array (natural range <>) of t_h;
    signal s_xr, s_xi : signed(15 downto 0) := (others => '0');
    signal s_cr, s_ci : t_ha(15 to 21) := (others => (others => '0'));
    type t_za is array (15 to 20) of signed(11 downto 0);
    signal s_cz   : t_za := (others => (others => '0'));

    -- gain and seed
    signal s_plr, s_phr, s_pli, s_phi_p : signed(20 downto 0) := (others => '0');
    signal s_tr, s_ti : signed(20 downto 0) := (others => '0');
    signal s_small : std_logic := '0';
    signal s_acc  : unsigned(10 downto 0) := (others => '0');
    signal s_ivr, s_ivi : signed(11 downto 0) := (others => '0');
    signal s_gr, s_gi : t_h := (others => '0');

    -- spread
    type t_vl  is array (1 to 8) of t_h;
    type t_vls is array (0 to 2) of t_vl;
    signal s_v    : t_vls := (others => (others => (others => '0')));
    signal s_w6   : t_ha(0 to 2) := (others => (others => '0'));
    type t_d1 is array (natural range <>) of signed(C_W downto 0);
    type t_d2 is array (natural range <>) of signed(C_W + 1 downto 0);
    signal s_dl, s_dr : t_d1(0 to 2) := (others => (others => '0'));
    signal s_lap  : t_d2(0 to 2) := (others => (others => '0'));
    signal s_wo   : t_ha(0 to 2) := (others => (others => '0'));

    -- soften
    type t_ql  is array (1 to 3) of t_h;
    type t_qls is array (0 to 1) of t_ql;
    signal s_q    : t_qls := (others => (others => (others => '0')));
    signal s_sdl, s_sdr : t_d1(0 to 1) := (others => (others => '0'));
    signal s_slap : t_d2(0 to 1) := (others => (others => '0'));
    signal s_so   : t_ha(0 to 1) := (others => (others => '0'));

    -- display
    signal s_dadr, s_dadr2 : unsigned(7 downto 0) := (others => '0');
    signal s_oc2  : std_logic := '0';
    signal s_xar, s_xai : signed(14 downto 0) := (others => '0');
    signal s_nr16, s_ni16 : signed(6 downto 0) := (others => '0');
    signal s_ry, s_y17, s_y18 : unsigned(8 downto 0) := (others => '0');
    signal s_rsc  : unsigned(6 downto 0) := (others => '0');
    signal s_par, s_pai : signed(10 downto 0) := (others => '0');
    signal s_pbr, s_pbi : signed(9 downto 0) := (others => '0');
    signal s_c18r, s_c18i : signed(9 downto 0) := (others => '0');
    signal s_yy   : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_uu, s_vv : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- output filters
    signal s_w1, s_w2 : unsigned(9 downto 0) := to_unsigned(64, 10);
    type t_fyd is array (21 to 27) of unsigned(9 downto 0);
    signal s_fy   : t_fyd := (others => to_unsigned(64, 10));
    signal s_ud, s_vd : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_ua2, s_ua2a, s_ua2b, s_va2, s_va2a, s_va2b : unsigned(10 downto 0) := to_unsigned(1024, 11);
    signal s_ua4, s_va4 : unsigned(11 downto 0) := to_unsigned(2048, 12);
    type t_a4d is array (1 to 4) of unsigned(11 downto 0);
    signal s_ua4d, s_va4d : t_a4d := (others => to_unsigned(2048, 12));
    signal s_ua8, s_ua8d, s_va8, s_va8d : unsigned(12 downto 0) := to_unsigned(4096, 13);
    signal s_fu, s_fv : unsigned(9 downto 0) := to_unsigned(512, 10);

    ---------------------------------------------------------------------------
    -- Controls, once a field
    ---------------------------------------------------------------------------
    signal s_sq   : std_logic_vector(4 downto 1) := (others => '0');
    signal s_h1, s_h3 : unsigned(9 downto 0) := (others => '0');
    signal s_k2, s_k4, s_k5, s_k6, s_k12 : unsigned(9 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_th0  : unsigned(8 downto 0) := (others => '0');
    signal s_lf   : unsigned(9 downto 0) := (others => '0');
    signal s_ac   : unsigned(7 downto 0) := (others => '0');
    signal s_nb   : unsigned(5 downto 0) := (others => '0');
    signal s_z5   : unsigned(12 downto 0) := (others => '0');
    signal s_nglo : unsigned(5 downto 0) := to_unsigned(24, 6);
    signal s_lk0, s_lk : signed(10 downto 0) := (others => '0');
    signal s_nfl, s_fn : unsigned(5 downto 0) := (others => '0');
    signal s_fph  : std_logic := '0';
    signal s_th   : unsigned(10 downto 0) := to_unsigned(128, 11);
    signal s_pa   : signed(14 downto 0) := (others => '0');
    signal s_pb   : signed(14 downto 0) := (others => '0');
    signal s_pp   : unsigned(7 downto 0) := (others => '0');
    signal s_ncc  : unsigned(7 downto 0) := to_unsigned(32, 8);
    signal s_scd  : unsigned(2 downto 0) := (others => '0');
    signal s_rch, s_str : std_logic_vector(1 downto 0) := "00";
    signal s_step : unsigned(10 downto 0) := to_unsigned(1265, 11);
    signal s_phi  : unsigned(10 downto 0) := (others => '0');
    signal s_vp   : signed(11 downto 0) := to_signed(1024, 12);   -- the seed vector
    signal s_vq   : signed(11 downto 0) := to_signed(0, 12);

    signal s_out : t_video_stream_yuv444_30b;

begin

    ---------------------------------------------------------------------------
    -- Timing class (free running)
    ---------------------------------------------------------------------------
    p_tid : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            case to_integer(unsigned(s_tid)) is
                when 4          => s_tc <= "101";   -- 480p
                when 0          => s_tc <= "110";   -- 480i
                when 12         => s_tc <= "011";   -- 576p
                when 8          => s_tc <= "100";   -- 576i
                when 5 | 6 | 14 => s_tc <= "010";   -- 720p
                when 1 | 2 | 10 => s_tc <= "001";   -- 1080i
                when others     => s_tc <= "000";   -- 1080p
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 1 | 2 | 4 | 5 | 6 | 8 | 10 | 12 | 14 => s_slow <= '0';   -- 60 / 50 fields
                when others                                   => s_slow <= '1';   -- 30, 25, 24
            end case;
            -- per class: how much one line does (x 1, 2, 1.5, 2, 4, 2, 4) and the constant that goes with it, the
            -- Pull offset, Spread offset, soften, the crowd box (width - 2, its delay, its shift), line width - 1,
            -- the Osc source's steps
            case s_tc is
                when "000" =>   -- 1080p
                    s_fsh <= "00"; s_f15 <= '0'; s_cb <= to_unsigned(920, 11);  s_lko <= to_unsigned(0, 10);
                    s_soff <= "10"; s_sft <= "01"; s_bwo <= to_unsigned(22, 5); s_bdl <= "00"; s_ish <= "11"; s_sd <= '0';
                    s_wm1 <= to_unsigned(1919, 11); s_vstep_x <= "010"; s_vstep_y <= to_unsigned(256, 12);
                when "001" =>   -- 1080i
                    s_fsh <= "01"; s_f15 <= '0'; s_cb <= to_unsigned(960, 11);  s_lko <= to_unsigned(256, 10);
                    s_soff <= "11"; s_sft <= "00"; s_bwo <= to_unsigned(22, 5); s_bdl <= "00"; s_ish <= "10"; s_sd <= '0';
                    s_wm1 <= to_unsigned(1919, 11); s_vstep_x <= "010"; s_vstep_y <= to_unsigned(512, 12);
                when "010" =>   -- 720p
                    s_fsh <= "00"; s_f15 <= '1'; s_cb <= to_unsigned(940, 11);  s_lko <= to_unsigned(150, 10);
                    s_soff <= "01"; s_sft <= "01"; s_bwo <= to_unsigned(14, 5); s_bdl <= "01"; s_ish <= "10"; s_sd <= '0';
                    s_wm1 <= to_unsigned(1279, 11); s_vstep_x <= "011"; s_vstep_y <= to_unsigned(384, 12);
                when "011" =>   -- 576p
                    s_fsh <= "01"; s_f15 <= '0'; s_cb <= to_unsigned(960, 11);  s_lko <= to_unsigned(232, 10);
                    s_soff <= "00"; s_sft <= "10"; s_bwo <= to_unsigned(10, 5); s_bdl <= "10"; s_ish <= "01"; s_sd <= '1';
                    s_wm1 <= to_unsigned(719, 11); s_vstep_x <= "100"; s_vstep_y <= to_unsigned(480, 12);
                when "100" =>   -- 576i
                    s_fsh <= "10"; s_f15 <= '0'; s_cb <= to_unsigned(1040, 11); s_lko <= to_unsigned(488, 10);
                    s_soff <= "01"; s_sft <= "01"; s_bwo <= to_unsigned(10, 5); s_bdl <= "10"; s_ish <= "00"; s_sd <= '1';
                    s_wm1 <= to_unsigned(719, 11); s_vstep_x <= "100"; s_vstep_y <= to_unsigned(960, 12);
                when "101" =>   -- 480p
                    s_fsh <= "01"; s_f15 <= '0'; s_cb <= to_unsigned(960, 11);  s_lko <= to_unsigned(300, 10);
                    s_soff <= "00"; s_sft <= "10"; s_bwo <= to_unsigned(10, 5); s_bdl <= "10"; s_ish <= "01"; s_sd <= '1';
                    s_wm1 <= to_unsigned(719, 11); s_vstep_x <= "100"; s_vstep_y <= to_unsigned(576, 12);
                when others =>  -- 480i
                    s_fsh <= "10"; s_f15 <= '0'; s_cb <= to_unsigned(1040, 11); s_lko <= to_unsigned(555, 10);
                    s_soff <= "01"; s_sft <= "01"; s_bwo <= to_unsigned(10, 5); s_bdl <= "10"; s_ish <= "00"; s_sd <= '1';
                    s_wm1 <= to_unsigned(719, 11); s_vstep_x <= "100"; s_vstep_y <= to_unsigned(1138, 12);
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
    -- Input side: latch, vertical blanking, Osc source, sync ring
    ---------------------------------------------------------------------------
    p_in : process(clk)
        variable v_xp, v_yi, v_u1, v_u2 : unsigned(11 downto 0);
        variable v_t1 : unsigned(7 downto 0);
        variable v_t2 : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            -- t1 .. t5: the luma (g_avid is t4 = c0, so s_yq(5) is c1)
            s_yq(1) <= unsigned(data_in.y);
            for i in 2 to 5 loop
                s_yq(i) <= s_yq(i - 1);
            end loop;
            s_sy1 <= data_in.field_n & data_in.vsync_n & data_in.hsync_n;

            s_av(1) <= g_avid;
            for i in 2 to 50 loop
                s_av(i) <= s_av(i - 1);
            end loop;

            -- vertical blanking = no active video for 1024 clocks
            s_fld <= '0';
            if g_avid = '1' then
                s_nav <= (others => '0');
            elsif s_nav(10) = '0' then
                s_nav <= s_nav + 1;
                if s_nav = 1023 then
                    s_fld <= '1';
                end if;
            end if;

            -- a field's first line (held until that line has been stored)
            if s_fld = '1' then
                s_first <= '1';
            elsif s_av(50) = '1' and s_av(49) = '0' then
                s_first <= '0';
            end if;

            -- virtual coordinates (1080-line units) for the Osc source
            if g_avid = '0' then
                s_vx <= (others => '0');
            else
                s_vx <= s_vx + resize(s_vstep_x, 13);
            end if;
            if s_nav(10) = '1' then
                s_vy <= (others => '0');
            elsif s_av(1) = '1' and g_avid = '0' then
                s_vy <= s_vy + resize(s_vstep_y, 19);
            end if;
            v_yi := resize(s_vy(18 downto 8), 12);
            s_o1 <= v_yi + resize(s_fc, 12);
            s_o2 <= v_yi - resize(s_fc & '0', 12);

            -- c1: Osc = two sets of slow diagonal bands
            v_xp := s_vx(12 downto 1);
            v_u1 := v_xp + s_o1;
            v_u2 := v_xp - s_o2;
            if v_u1(8) = '1' then v_t1 := not v_u1(7 downto 0); else v_t1 := v_u1(7 downto 0); end if;
            if v_u2(7) = '1' then v_t2 := not v_u2(6 downto 0); else v_t2 := v_u2(6 downto 0); end if;
            s_osc <= to_unsigned(64, 10) + resize(v_t1 & '0', 10) + resize(v_t2 & '0', 10);

            -- c2: the source; black outside the line
            if s_av(1) = '0' then
                s_yb <= to_unsigned(64, 10);
            elsif s_sw(4) = '1' then
                s_yb <= s_osc;
            else
                s_yb <= s_yq(5);
            end if;

            s_wp <= s_wp + 1;
        end if;
    end process;

    p_rrs : process(clk)
    begin
        if rising_edge(clk) then
            r_rs(to_integer(s_wp)) <= "0000000000000" & s_sy1;
            s_rs_q <= r_rs(to_integer(s_wp - C_N_S));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Level -> the picture's loss. The level is the luma boxed over the eight
    -- pixels from this one on, so it arrives just when the gain wants it.
    ---------------------------------------------------------------------------
    p_lvl : process(clk)
        variable v_p10 : unsigned(9 downto 0);
        variable v_d   : signed(11 downto 0);
        variable v_n9  : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            -- c3 .. c5 (of the last sample): two, four, eight
            s_yd  <= s_yb;
            s_p1  <= resize(s_yb, 11) + resize(s_yd, 11);
            s_p1a <= s_p1;
            s_p1b <= s_p1a;
            s_p2  <= resize(s_p1, 12) + resize(s_p1b, 12);
            s_p2d(1) <= s_p2;
            for i in 2 to 4 loop
                s_p2d(i) <= s_p2d(i - 1);
            end loop;
            s_p3  <= resize(s_p2, 13) + resize(s_p2d(4), 13);

            -- c6: above black, or below white, 0 .. 876
            v_p10 := s_p3(12 downto 3);
            if s_sw(2) = '1' then
                v_d := to_signed(940, 12) - signed(resize(v_p10, 12));
            else
                v_d := signed(resize(v_p10, 12)) - to_signed(64, 12);
            end if;
            if v_d(11) = '1' then
                s_lv <= (others => '0');
            elsif v_d > 876 then
                s_lv <= to_unsigned(876, 10);
            else
                s_lv <= unsigned(v_d(9 downto 0));
            end if;

            -- c7, c8: x Camera, in halves
            s_ml <= f_mul(signed('0' & s_lv), s_ac(3 downto 0));
            s_mh <= f_mul(signed('0' & s_lv), s_ac(7 downto 4));
            s_ps <= unsigned(resize(s_ml, 19) + shift_left(resize(s_mh, 19), 4));

            -- c9: the loss before its limits (floor - level x Camera)
            s_ng0 <= signed(resize(s_ncc, 10)) - signed(resize(s_ps(18 downto 10), 10));

            -- c10: held to 6 .. Hang; a seed may light when it is under 32
            if s_ng0 < 6 then
                s_n1 <= to_unsigned(6, 7);
            elsif s_ng0 > signed(resize(s_nglo, 10)) then
                s_n1 <= resize(s_nglo, 7);
            else
                s_n1 <= unsigned(s_ng0(6 downto 0));
            end if;
            if s_ng0 < 32 then
                s_iok <= '1';
            else
                s_iok <= '0';
            end if;
            s_iokd <= s_iokd(4 downto 1) & s_iok;

            -- c11: x what one line does; c12: the constant less that
            if s_f15 = '1' then
                s_nf <= resize(s_n1, 9) + resize(s_n1(6 downto 1), 9);
            else
                case s_fsh is
                    when "00"   => s_nf <= resize(s_n1, 9);
                    when "01"   => s_nf <= resize(s_n1 & '0', 9);
                    when others => s_nf <= s_n1 & "00";
                end case;
            end if;
            s_gg <= s_cb - resize(s_nf, 11);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The line: one write, one read. The read is for the pixel at c0.
    ---------------------------------------------------------------------------
    p_rw : process(clk)
    begin
        if rising_edge(clk) then
            if s_av(50) = '1' then
                r_w(to_integer(s_wa)) <= s_wd;
            end if;
            s_wq <= r_w(to_integer(s_ra));
        end if;
    end process;

    p_rdd : process(clk)
    begin
        if rising_edge(clk) then
            r_dd(to_integer(s_wp)) <= std_logic_vector(s_wr) & std_logic_vector(s_wi);
            s_ddq <= r_dd(to_integer(s_wp - C_N_R));
        end if;
    end process;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            s_romq <= C_ROM(to_integer(s_dadr2));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Strength, its place, the pull's angle, the bleach and cap
    ---------------------------------------------------------------------------
    p_amp : process(clk)
        variable v_dd  : signed(16 downto 0);
        variable v_e   : unsigned(3 downto 0);
        variable v_s13 : unsigned(12 downto 0);
        variable v_m   : unsigned(5 downto 0);
        variable v_c   : unsigned(3 downto 0);
        variable v_mt  : unsigned(8 downto 0);
        variable v_ix  : unsigned(4 downto 0);
    begin
        if rising_edge(clk) then
            if g_avid = '1' then
                s_ra <= s_ra + 1;
            else
                s_ra <= (others => '0');
            end if;

            -- c2: the stored light in fabric
            s_wr <= signed(s_wq(31 downto 16));
            s_wi <= signed(s_wq(15 downto 0));

            -- c3: sizes of the two halves; c4: larger and smaller
            if s_wr(15) = '1' then s_ar <= unsigned(-s_wr); else s_ar <= unsigned(s_wr); end if;
            if s_wi(15) = '1' then s_ai <= unsigned(-s_wi); else s_ai <= unsigned(s_wi); end if;
            if s_ar >= s_ai then
                s_m <= s_ar;  s_n <= s_ai;
            else
                s_m <= s_ai;  s_n <= s_ar;
            end if;

            -- c5, c6: strength = larger + max(smaller / 2 - larger / 8, 0)
            v_dd := signed(resize(s_n(15 downto 1), 17)) - signed(resize(s_m(15 downto 3), 17));
            if v_dd(16) = '1' then
                s_dlt <= (others => '0');
            else
                s_dlt <= unsigned(v_dd(14 downto 0));
            end if;
            s_md  <= s_m;
            s_amp <= resize(s_md, 17) + resize(s_dlt, 17);

            -- c7: the place of the leading one: 0 = under 64, 1 .. 11 = bit 6 .. 16
            if    s_amp(16) = '1' then s_pos <= to_unsigned(11, 4);
            elsif s_amp(15) = '1' then s_pos <= to_unsigned(10, 4);
            elsif s_amp(14) = '1' then s_pos <= to_unsigned(9, 4);
            elsif s_amp(13) = '1' then s_pos <= to_unsigned(8, 4);
            elsif s_amp(12) = '1' then s_pos <= to_unsigned(7, 4);
            elsif s_amp(11) = '1' then s_pos <= to_unsigned(6, 4);
            elsif s_amp(10) = '1' then s_pos <= to_unsigned(5, 4);
            elsif s_amp(9) = '1'  then s_pos <= to_unsigned(4, 4);
            elsif s_amp(8) = '1'  then s_pos <= to_unsigned(3, 4);
            elsif s_amp(7) = '1'  then s_pos <= to_unsigned(2, 4);
            elsif s_amp(6) = '1'  then s_pos <= to_unsigned(1, 4);
            else                       s_pos <= to_unsigned(0, 4);
            end if;
            s_a7 <= s_amp;

            -- c8: the six bits below it; then four clocks to wait for the crowd's box
            case to_integer(s_pos) is
                when 1      => s_m6(8) <= s_a7(5 downto 0);
                when 2      => s_m6(8) <= s_a7(6 downto 1);
                when 3      => s_m6(8) <= s_a7(7 downto 2);
                when 4      => s_m6(8) <= s_a7(8 downto 3);
                when 5      => s_m6(8) <= s_a7(9 downto 4);
                when 6      => s_m6(8) <= s_a7(10 downto 5);
                when 7      => s_m6(8) <= s_a7(11 downto 6);
                when 8      => s_m6(8) <= s_a7(12 downto 7);
                when 9      => s_m6(8) <= s_a7(13 downto 8);
                when 10     => s_m6(8) <= s_a7(14 downto 9);
                when 11     => s_m6(8) <= s_a7(15 downto 10);
                when others => s_m6(8) <= (others => '0');
            end case;
            s_pd(8) <= s_pos;
            for i in 9 to 12 loop
                s_m6(i) <= s_m6(i - 1);
                s_pd(i) <= s_pd(i - 1);
            end loop;

            -- c13: pull: 512 (place - 8) + 8 x bits + Pull; nothing under 256
            v_c := s_pd(12);
            v_m := s_m6(12);
            v_e := v_c - 3;
            v_s13 := v_e & v_m & "000";
            s_ss <= signed(resize(v_s13, 14)) + resize(s_lk, 14);
            if v_c < 3 then
                s_kz <= '1';
            else
                s_kz <= '0';
            end if;

            -- c13: cap less bleach, + 40: a5 = strength >> 5; bleach = clip(a5 - 32, 0, 40), cap = clip(a5 - 160, 0, 127)
            case to_integer(v_c) is
                when 0 | 1 | 2 | 3 | 4 =>
                    s_t40(13) <= to_unsigned(40, 7);
                when 5 =>
                    s_t40(13) <= to_unsigned(40, 7) - resize(v_m(5 downto 1), 7);
                when 6 =>
                    if v_m(5 downto 3) /= "000" then
                        s_t40(13) <= (others => '0');
                    else
                        s_t40(13) <= to_unsigned(8, 7) - resize(v_m(2 downto 0), 7);
                    end if;
                when 7 =>
                    if v_m(5 downto 4) = "00" then
                        s_t40(13) <= (others => '0');
                    else
                        s_t40(13) <= (v_m & '0') - to_unsigned(32, 7);
                    end if;
                when 8 =>
                    if v_m(5 downto 3) /= "000" then
                        s_t40(13) <= (others => '1');
                    else
                        s_t40(13) <= "11" & v_m(2 downto 0) & "00";
                    end if;
                when others =>
                    s_t40(13) <= (others => '1');
            end case;
            for i in 14 to 18 loop
                s_t40(i) <= s_t40(i - 1);
            end loop;

            -- c13: the display ROM's address
            if v_c = 0 then
                s_dadr <= (others => '0');
            elsif v_c > 8 then
                s_dadr <= (others => '1');
            else
                v_e := v_c - 1;
                s_dadr <= v_e(2 downto 0) & v_m(5 downto 1);
            end if;

            -- c14: the angle = (256 + low byte) << (rest - 8), 0 .. 2047 (14 bits a turn)
            v_mt := '1' & unsigned(s_ss(7 downto 0));
            v_ix := unsigned(s_ss(12 downto 8));
            if s_kz = '1' or s_ss(13) = '1' then
                s_ang <= (others => '0');
            else
                case to_integer(v_ix) is
                    when 0      => s_ang <= resize(v_mt(8 downto 8), 11);
                    when 1      => s_ang <= resize(v_mt(8 downto 7), 11);
                    when 2      => s_ang <= resize(v_mt(8 downto 6), 11);
                    when 3      => s_ang <= resize(v_mt(8 downto 5), 11);
                    when 4      => s_ang <= resize(v_mt(8 downto 4), 11);
                    when 5      => s_ang <= resize(v_mt(8 downto 3), 11);
                    when 6      => s_ang <= resize(v_mt(8 downto 2), 11);
                    when 7      => s_ang <= resize(v_mt(8 downto 1), 11);
                    when 8      => s_ang <= resize(v_mt, 11);
                    when 9      => s_ang <= resize(v_mt & '0', 11);
                    when 10     => s_ang <= v_mt & "00";
                    when others => s_ang <= (others => '1');
                end case;
            end if;

            -- c19: cap less bleach x what one line does; c20: the gain before the crowd
            if s_f15 = '1' then
                s_tf <= resize(s_t40(18), 9) + resize(s_t40(18)(6 downto 1), 9);
            else
                case s_fsh is
                    when "00"   => s_tf <= resize(s_t40(18), 9);
                    when "01"   => s_tf <= resize(s_t40(18) & '0', 9);
                    when others => s_tf <= s_t40(18) & "00";
                end case;
            end if;
            s_bb <= signed(resize(s_gg, 12)) - signed(resize(s_tf, 12));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Crowd: the strength (>> 7, at most 63) summed over the 24, 16 or 12
    -- pixels around, as a running sum (in, less the one a box width back).
    -- The sum is cleared whenever the line has been dark for a box width.
    ---------------------------------------------------------------------------
    p_inh : process(clk)
        variable v_a  : unsigned(5 downto 0);
        variable v_s  : signed(12 downto 0);
        variable v_s2 : unsigned(11 downto 0);
        variable v_r  : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            -- c7: the strength, short; then its wait (the narrower boxes start later, to stay centred)
            if s_av(6) = '0' then
                s_a6(0) <= (others => '0');
            elsif s_amp(16 downto 13) /= "0000" then
                s_a6(0) <= (others => '1');
            else
                s_a6(0) <= s_amp(12 downto 7);
            end if;
            for i in 1 to 6 loop
                s_a6(i) <= s_a6(i - 1);
            end loop;
            case s_bdl is
                when "00"   => v_a := s_a6(0);
                when "01"   => v_a := s_a6(4);
                when others => v_a := s_a6(6);
            end case;

            r_ih(to_integer(s_wp)) <= "0000000000" & std_logic_vector(v_a);
            s_ihq <= r_ih(to_integer(s_wp - resize(s_bwo, 8)));
            s_ih2 <= unsigned(s_ihq(5 downto 0));

            s_df <= signed(resize(v_a, 7)) - signed(resize(s_ih2, 7));
            if s_av(6) = '0' and s_av(45) = '0' then
                s_sum <= (others => '0');
            else
                v_s   := signed(resize(s_sum, 13)) + resize(s_df, 13);
                s_sum <= unsigned(v_s(10 downto 0));
            end if;

            -- x 1.25, >> 2 .. 5
            v_s2 := resize(s_sum, 12) + resize(s_sum(10 downto 2), 12);
            case s_ish is
                when "00"   => s_inh <= v_s2(11 downto 2);
                when "01"   => s_inh <= resize(v_s2(11 downto 3), 10);
                when "10"   => s_inh <= resize(v_s2(11 downto 4), 10);
                when others => s_inh <= resize(v_s2(11 downto 5), 10);
            end case;

            -- c21: the gain, 512 .. 1023 of 1024 (the rotator's 1.16442 is in it)
            v_r := resize(s_bb, 13) - signed(resize(s_inh, 13));
            if v_r(12) = '1' or v_r(11 downto 9) = "000" then
                s_wqq <= to_unsigned(512, 10);
            elsif v_r(11 downto 10) /= "00" then
                s_wqq <= to_unsigned(1023, 10);
            else
                s_wqq <= unsigned(v_r(9 downto 0));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Turn back by the angle: seven steps (the angle is under 1/8 turn, so no
    -- quadrant swap). Then the gain, and the seed.
    ---------------------------------------------------------------------------
    p_turn : process(clk)
        variable v_pos : std_logic;
        variable v_gate : std_logic;
    begin
        if rising_edge(clk) then
            -- c14: the light as read, out of its ring
            s_xr <= signed(s_ddq(31 downto 16));
            s_xi <= signed(s_ddq(15 downto 0));

            -- c15: the first step turns forward only for angle zero
            if s_ang = 0 then
                v_pos := '1';
                s_cz(15) <= to_signed(-C_ATAN(1), 12);
            else
                v_pos := '0';
                s_cz(15) <= to_signed(C_ATAN(1), 12) - signed(resize(s_ang, 12));
            end if;
            s_cr(15) <= f_adr(s_xr, shift_right(s_xi, 1), s_xi(0), not v_pos);
            s_ci(15) <= f_adr(s_xi, shift_right(s_xr, 1), s_xr(0), v_pos);

            -- c16 .. c21: R +- I >> i, I -+ R >> i, towards angle zero
            for i in 2 to 7 loop
                v_pos := not s_cz(13 + i)(11);
                s_cr(14 + i) <= f_adr(s_cr(13 + i), shift_right(s_ci(13 + i), i), s_ci(13 + i)(i - 1), not v_pos);
                s_ci(14 + i) <= f_adr(s_ci(13 + i), shift_right(s_cr(13 + i), i), s_cr(13 + i)(i - 1), v_pos);
                if i < 7 then
                    if v_pos = '1' then
                        s_cz(14 + i) <= s_cz(13 + i) - to_signed(C_ATAN(i), 12);
                    else
                        s_cz(14 + i) <= s_cz(13 + i) + to_signed(C_ATAN(i), 12);
                    end if;
                end if;
            end loop;

            -- c22: x gain, in halves; is the light small; the seed counter
            s_plr   <= f_mul(s_cr(21), s_wqq(4 downto 0));
            s_phr   <= f_mul(s_cr(21), s_wqq(9 downto 5));
            s_pli   <= f_mul(s_ci(21), s_wqq(4 downto 0));
            s_phi_p <= f_mul(s_ci(21), s_wqq(9 downto 5));
            if (s_cr(21)(15 downto 11) = "00000" or s_cr(21)(15 downto 11) = "11111") and
               (s_ci(21)(15 downto 11) = "00000" or s_ci(21)(15 downto 11) = "11111") then
                s_small <= '1';
            else
                s_small <= '0';
            end if;
            if s_av(21) = '1' then
                s_acc <= s_acc + s_step;
            else
                s_acc <= s_phi;
            end if;

            -- c23: the product >> 5 (floor); the seed for this pixel, one of four phases
            s_tr <= resize(s_plr(20 downto 5), 21) + s_phr;
            s_ti <= resize(s_pli(20 downto 5), 21) + s_phi_p;
            if s_acc < s_th and s_small = '1' and s_iokd(5) = '1' then
                v_gate := '1';
            else
                v_gate := '0';
            end if;
            if v_gate = '0' then
                s_ivr <= (others => '0');
                s_ivi <= (others => '0');
            else
                case s_acc(1 downto 0) is
                    when "00"   => s_ivr <= s_vp;      s_ivi <= s_vq;
                    when "01"   => s_ivr <= not s_vq;  s_ivi <= s_vp;
                    when "10"   => s_ivr <= not s_vp;  s_ivi <= not s_vq;
                    when others => s_ivr <= s_vq;      s_ivi <= not s_vp;
                end case;
            end if;

            -- c24: >> 5 more, rounded, + the seed
            s_gr <= f_adr(resize(s_ivr, C_W), s_tr(20 downto 5), s_tr(4), '0');
            s_gi <= f_adr(resize(s_ivi, C_W), s_ti(20 downto 5), s_ti(4), '0');
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Spread: three half steps (I, R, I), each seven clocks: the pixel sits at
    -- K + 4 while its two neighbours are taken at K + 4 -+ reach; the two
    -- differences (K + 5), their sum (K + 6), the update (K + 7). The half
    -- that waits rides a block-RAM ring. Then soften, both halves at once.
    ---------------------------------------------------------------------------
    p_ring : process(clk)
    begin
        if rising_edge(clk) then
            r_s0(to_integer(s_wp)) <= std_logic_vector(s_gi);
            s_sq0 <= r_s0(to_integer(s_wp - 4));
            r_s1(to_integer(s_wp)) <= std_logic_vector(s_v(0)(7));
            s_sq1 <= r_s1(to_integer(s_wp - 4));
            r_s2(to_integer(s_wp)) <= std_logic_vector(s_v(1)(7));
            s_sq2 <= r_s2(to_integer(s_wp - 4));
            s_w6(0) <= signed(s_sq0);
            s_w6(1) <= signed(s_sq1);
            s_w6(2) <= signed(s_sq2);
        end if;
    end process;

    p_spr : process(clk)
        variable v_vin, v_ld, v_lg : t_h;
        variable v_avd, v_avg : std_logic;
        variable v_x, v_a1, v_s : signed(C_W downto 0);
    begin
        if rising_edge(clk) then
            for h in 0 to 2 loop
                if h = 0 then
                    v_vin := s_gr;       -- lap of R updates I
                elsif h = 1 then
                    v_vin := s_wo(0);    -- lap of I updates R
                else
                    v_vin := s_wo(1);    -- lap of R updates I
                end if;
                s_v(h)(1) <= v_vin;
                for j in 2 to 8 loop
                    s_v(h)(j) <= s_v(h)(j - 1);
                end loop;

                case s_rch is
                    when "10" =>
                        v_ld := v_vin;      v_avd := s_av(24 + 7 * h);
                        v_lg := s_v(h)(8);  v_avg := s_av(32 + 7 * h);
                    when "01" =>
                        v_ld := s_v(h)(2);  v_avd := s_av(26 + 7 * h);
                        v_lg := s_v(h)(6);  v_avg := s_av(30 + 7 * h);
                    when others =>
                        v_ld := s_v(h)(3);  v_avd := s_av(27 + 7 * h);
                        v_lg := s_v(h)(5);  v_avg := s_av(29 + 7 * h);
                end case;
                if v_avd = '1' then
                    s_dr(h) <= resize(v_ld, C_W + 1) - resize(s_v(h)(4), C_W + 1);
                else
                    s_dr(h) <= (others => '0');
                end if;
                if v_avg = '1' then
                    s_dl(h) <= resize(v_lg, C_W + 1) - resize(s_v(h)(4), C_W + 1);
                else
                    s_dl(h) <= (others => '0');
                end if;

                if s_str = "00" then
                    s_lap(h) <= (others => '0');
                else
                    s_lap(h) <= resize(s_dl(h), C_W + 2) + resize(s_dr(h), C_W + 2);
                end if;

                -- the middle half step is a full step, the outer two are halves
                if h = 1 then
                    if s_str(1) = '1' then
                        v_x := resize(s_lap(h)(C_W + 1 downto 2), C_W + 1);    -- >> 3
                    else
                        v_x := resize(s_lap(h)(C_W + 1 downto 3), C_W + 1);    -- >> 4
                    end if;
                    v_x := not v_x;
                else
                    if s_str(1) = '1' then
                        v_x := resize(s_lap(h)(C_W + 1 downto 3), C_W + 1);    -- >> 4
                    else
                        v_x := resize(s_lap(h)(C_W + 1 downto 4), C_W + 1);    -- >> 5
                    end if;
                end if;
                v_a1 := s_w6(h) & '1';
                v_s  := v_a1 + v_x;
                s_wo(h) <= v_s(C_W downto 1);
            end loop;

            -- soften (K = 45): R is s_v(2)(7), I is s_wo(2)
            for h in 0 to 1 loop
                if h = 0 then
                    v_vin := s_v(2)(7);
                else
                    v_vin := s_wo(2);
                end if;
                s_q(h)(1) <= v_vin;
                s_q(h)(2) <= s_q(h)(1);
                s_q(h)(3) <= s_q(h)(2);
                if s_av(45) = '1' then
                    s_sdr(h) <= resize(v_vin, C_W + 1) - resize(s_q(h)(1), C_W + 1);
                else
                    s_sdr(h) <= (others => '0');
                end if;
                if s_av(47) = '1' then
                    s_sdl(h) <= resize(s_q(h)(2), C_W + 1) - resize(s_q(h)(1), C_W + 1);
                else
                    s_sdl(h) <= (others => '0');
                end if;
                s_slap(h) <= resize(s_sdl(h), C_W + 2) + resize(s_sdr(h), C_W + 2);
                case s_sft is
                    when "00"   => v_x := resize(s_slap(h)(C_W + 1 downto 2), C_W + 1);    -- >> 3
                    when "01"   => v_x := resize(s_slap(h)(C_W + 1 downto 3), C_W + 1);    -- >> 4
                    when others => v_x := resize(s_slap(h)(C_W + 1 downto 4), C_W + 1);    -- >> 5
                end case;
                v_a1 := s_q(h)(3) & '1';
                v_s  := v_a1 + v_x;
                s_so(h) <= v_s(C_W downto 1);
            end loop;

            -- c50: store. A field's first line stores no light.
            if s_first = '1' then
                s_wd <= (others => '0');
            else
                s_wd <= std_logic_vector(s_so(0)) & std_logic_vector(s_so(1));
            end if;
            if s_av(50) = '1' then
                s_wa <= s_wa + 1;
            else
                s_wa <= (others => '0');
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Display: the line as it was read
    ---------------------------------------------------------------------------
    p_dsp : process(clk)
        variable v_xa  : signed(14 downto 0);
        variable v_b14 : signed(13 downto 0);
        variable v_c   : signed(14 downto 0);
    begin
        if rising_edge(clk) then
            -- c14: the ROM address in fabric (its top three bits are the octave)
            s_dadr2 <= s_dadr;

            -- c15: the halves >> 1 .. 4
            s_oc2 <= s_dadr2(7);
            case s_dadr2(6 downto 5) is
                when "00"   => s_xar <= s_xr(15 downto 1);
                               s_xai <= s_xi(15 downto 1);
                when "01"   => s_xar <= resize(s_xr(15 downto 2), 15);
                               s_xai <= resize(s_xi(15 downto 2), 15);
                when "10"   => s_xar <= resize(s_xr(15 downto 3), 15);
                               s_xai <= resize(s_xi(15 downto 3), 15);
                when others => s_xar <= resize(s_xr(15 downto 4), 15);
                               s_xai <= resize(s_xi(15 downto 4), 15);
            end case;

            -- c16: >> 4 more for the top four octaves, held to seven bits; the ROM word in fabric
            if s_oc2 = '1' then
                v_xa := resize(s_xar(14 downto 4), 15);
            else
                v_xa := s_xar;
            end if;
            if v_xa(14 downto 6) = "000000000" or v_xa(14 downto 6) = "111111111" then
                s_nr16 <= v_xa(6 downto 0);
            elsif v_xa(14) = '0' then
                s_nr16 <= to_signed(63, 7);
            else
                s_nr16 <= to_signed(-64, 7);
            end if;
            if s_oc2 = '1' then
                v_xa := resize(s_xai(14 downto 4), 15);
            else
                v_xa := s_xai;
            end if;
            if v_xa(14 downto 6) = "000000000" or v_xa(14 downto 6) = "111111111" then
                s_ni16 <= v_xa(6 downto 0);
            elsif v_xa(14) = '0' then
                s_ni16 <= to_signed(63, 7);
            else
                s_ni16 <= to_signed(-64, 7);
            end if;
            s_ry  <= unsigned(s_romq(15 downto 7));
            s_rsc <= unsigned(s_romq(6 downto 0));

            -- c17: half x chroma scale, in two parts
            s_par <= f_mul(s_nr16, s_rsc(3 downto 0));
            s_pbr <= f_mul(s_nr16, s_rsc(6 downto 4));
            s_pai <= f_mul(s_ni16, s_rsc(3 downto 0));
            s_pbi <= f_mul(s_ni16, s_rsc(6 downto 4));
            s_y17 <= s_ry;

            -- c18: (product + 4) >> 3; White has none
            v_b14 := s_pbr & "0100";
            v_c   := resize(s_par, 15) + resize(v_b14, 15);
            if s_sw(0) = '1' then
                s_c18r <= (others => '0');
            else
                s_c18r <= v_c(12 downto 3);
            end if;
            v_b14 := s_pbi & "0100";
            v_c   := resize(s_pai, 15) + resize(v_b14, 15);
            if s_sw(0) = '1' then
                s_c18i <= (others => '0');
            else
                s_c18i <= v_c(12 downto 3);
            end if;
            s_y18 <= s_y17;

            -- c19: compose; black / neutral outside the line and on a field's first line
            if s_av(18) = '1' and s_first = '0' then
                s_yy <= s_y18 & '0';
                s_uu <= unsigned((not s_c18r(9)) & s_c18r(8 downto 0));
                s_vv <= unsigned((not s_c18i(9)) & s_c18i(8 downto 0));
            else
                s_yy <= to_unsigned(64, 10);
                s_uu <= to_unsigned(512, 10);
                s_vv <= to_unsigned(512, 10);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Output: [1 2 1] / 4 on Y (c21, then six clocks to wait for the chroma),
    -- [1 2 2 2 2 2 2 2 1] / 16 on U and V as sums of two, four, eight (c27)
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_s : unsigned(11 downto 0);
        variable v_t : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            s_w1 <= s_yy;
            s_w2 <= s_w1;
            v_s  := resize(s_yy, 12) + resize(s_w1 & '0', 12) + resize(s_w2, 12) + 2;
            s_fy(21) <= v_s(11 downto 2);
            for i in 22 to 27 loop
                s_fy(i) <= s_fy(i - 1);
            end loop;

            s_ud   <= s_uu;
            s_ua2  <= resize(s_uu, 11) + resize(s_ud, 11);
            s_ua2a <= s_ua2;
            s_ua2b <= s_ua2a;
            s_ua4  <= resize(s_ua2, 12) + resize(s_ua2b, 12);
            s_ua4d(1) <= s_ua4;
            s_vd   <= s_vv;
            s_va2  <= resize(s_vv, 11) + resize(s_vd, 11);
            s_va2a <= s_va2;
            s_va2b <= s_va2a;
            s_va4  <= resize(s_va2, 12) + resize(s_va2b, 12);
            s_va4d(1) <= s_va4;
            for i in 2 to 4 loop
                s_ua4d(i) <= s_ua4d(i - 1);
                s_va4d(i) <= s_va4d(i - 1);
            end loop;
            s_ua8  <= resize(s_ua4, 13) + resize(s_ua4d(4), 13);
            s_ua8d <= s_ua8;
            s_va8  <= resize(s_va4, 13) + resize(s_va4d(4), 13);
            s_va8d <= s_va8;
            v_t  := resize(s_ua8, 14) + resize(s_ua8d, 14) + 8;
            s_fu <= v_t(13 downto 4);
            v_t  := resize(s_va8, 14) + resize(s_va8d, 14) + 8;
            s_fv <= v_t(13 downto 4);

            -- syncs: ring out t30
            s_syo <= s_rs_q(2 downto 0);

            -- c28 = t32: gate (inside the program U is Cb and V is Cr; the hardware has them the other way round)
            if s_av(27) = '1' then
                s_out.y <= std_logic_vector(s_fy(27));
                s_out.u <= std_logic_vector(s_fv);
                s_out.v <= std_logic_vector(s_fu);
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= s_av(27);
            s_out.field_n <= s_syo(2);
            s_out.vsync_n <= s_syo(1);
            s_out.hsync_n <= s_syo(0);
        end if;
    end process;

    data_out <= s_out;

    ---------------------------------------------------------------------------
    -- Controls: taken once a field in vertical blanking, one small step a clock
    ---------------------------------------------------------------------------
    p_fld : process(clk)
        variable v_k  : unsigned(9 downto 0);
        variable v_u  : unsigned(9 downto 0);
        variable v_z  : unsigned(2 downto 0);
        variable v_c  : unsigned(3 downto 0);
        variable v_p  : signed(18 downto 0);
        variable v_nk : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            s_sq <= s_sq(3 downto 1) & s_fld;

            -- step 0: the controls (the two that pick places and zones hold still against converter noise)
            if s_fld = '1' then
                v_k := unsigned(registers_in(0));
                if f_move(v_k, s_h1) then s_h1 <= v_k; end if;
                v_k := unsigned(registers_in(2));
                if f_move(v_k, s_h3) then s_h3 <= v_k; end if;
                s_k2  <= unsigned(registers_in(1));
                s_k4  <= unsigned(registers_in(3));
                s_k5  <= unsigned(registers_in(4));
                s_k6  <= unsigned(registers_in(5));
                s_k12 <= unsigned(registers_in(7));
                s_sw  <= registers_in(6)(4 downto 0);
                if s_slow = '1' then
                    s_fc <= s_fc + 2;
                else
                    s_fc <= s_fc + 1;
                end if;
            end if;

            -- step 1
            if s_sq(1) = '1' then
                -- Density: seed pixels 32 .. 351 of every 2048
                s_th0 <= to_unsigned(32, 9) + resize(s_h1(9 downto 2), 9) + resize(s_h1(9 downto 4), 9);
                -- Floor 0 .. 574; Camera 0 .. 197; the floor's fixed part 1 .. 32
                s_lf  <= resize(s_k2(9 downto 1), 10) + resize(s_k2(9 downto 4), 10);
                s_ac  <= resize(s_k6(9 downto 3), 8) + resize(s_k6(9 downto 4), 8) + resize(s_k6(9 downto 7), 8);
                s_nb  <= to_unsigned(1, 6) + resize(s_k6(9 downto 5), 6);
                s_z5  <= resize(s_h3 & "00", 13) + resize(s_h3, 13);             -- Spread x 5
                -- Hang: the most a dark picture takes off a line, 24 (a strand hangs for ever) .. 55
                v_nk  := not s_k4;
                s_nglo <= to_unsigned(24, 6) + resize(v_nk(9 downto 5), 6);
                -- Pull: -844 .. -77 (256 an octave of the angle)
                v_u   := resize(s_k12(9 downto 1), 10) + resize(s_k12(9 downto 2), 10);
                s_lk0 <= signed(resize(v_u, 11)) - to_signed(844, 11);
                -- Flow: seed-phase steps a field
                if s_slow = '1' then
                    s_nfl <= s_k5(9 downto 5) & '0';
                else
                    s_nfl <= resize(s_k5(9 downto 5), 6);
                end if;
            end if;

            -- step 2
            if s_sq(2) = '1' then
                if s_sd = '1' then
                    s_th <= resize(s_th0 & '0', 11) + resize(s_th0(8 downto 1), 11) + resize(s_th0(8 downto 3), 11);
                elsif s_f15 = '1' then
                    s_th <= resize(s_th0, 11) + resize(s_th0(8 downto 1), 11);
                else
                    s_th <= resize(s_th0, 11);
                end if;
                s_pa <= f_mul(signed('0' & s_lf), s_ac(3 downto 0));
                s_pb <= f_mul(signed('0' & s_lf), s_ac(7 downto 4));
                v_z := s_z5(12 downto 10);
                v_c := resize(v_z, 4) + resize(s_soff, 4);
                if v_z = 0 then
                    s_scd <= "000";
                elsif v_c > 6 then
                    s_scd <= "110";
                else
                    s_scd <= v_c(2 downto 0);
                end if;
                s_lk <= s_lk0 + signed(resize(s_lko, 11));
            end if;

            -- step 3
            if s_sq(3) = '1' then
                v_p  := resize(s_pa, 19) + shift_left(resize(s_pb, 19), 4);
                s_pp <= unsigned(v_p(17 downto 10));
                case s_scd is
                    when "000"  => s_str <= "00"; s_rch <= "00";
                    when "001"  => s_str <= "01"; s_rch <= "00";
                    when "010"  => s_str <= "10"; s_rch <= "00";
                    when "011"  => s_str <= "01"; s_rch <= "01";
                    when "100"  => s_str <= "10"; s_rch <= "01";
                    when "101"  => s_str <= "01"; s_rch <= "10";
                    when others => s_str <= "10"; s_rch <= "10";
                end case;
                if s_sw(1) = '1' then
                    s_step <= s_th;
                else
                    s_step <= to_unsigned(1265, 11);
                end if;
            end if;

            -- step 4: the floor; Drift walks the seeds a pixel a field (two on the slow timings, one in two on SD)
            if s_sq(4) = '1' then
                s_ncc <= resize(s_nb, 8) + s_pp;
                if s_sw(3) = '1' then
                    if s_sd = '1' then
                        if s_fc(0) = '0' then
                            s_phi <= s_phi + s_step;
                        end if;
                    elsif s_slow = '1' then
                        s_phi <= s_phi + (s_step(9 downto 0) & '0');
                    else
                        s_phi <= s_phi + s_step;
                    end if;
                end if;
            end if;

            -- Flow: the seed vector turns 1/128 radian a step (p -= q >> 7, then q += p >> 7), floor
            if s_sq(3) = '1' then
                s_fn  <= s_nfl;
                s_fph <= '0';
            elsif s_fn /= 0 then
                if s_fph = '0' then
                    s_vp  <= s_vp - shift_right(s_vq, 7);
                    s_fph <= '1';
                else
                    s_vq  <= s_vq + shift_right(s_vp, 7);
                    s_fph <= '0';
                    s_fn  <= s_fn - 1;
                end if;
            end if;
        end if;
    end process;

end architecture;
