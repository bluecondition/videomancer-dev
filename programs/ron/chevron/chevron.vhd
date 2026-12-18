-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Chevron
-- Author:              czartroniks
--
-- One stored line of cells that can fire, and every scan line is its next
-- instant. A cell's clock runs at the brightness of the picture under it;
-- when the clock is full the cell fires, and a firing spreads to both
-- neighbours one pixel a line, so each firing draws a chevron down the
-- screen. A cell that has fired must rest before it can fire again. The
-- brightest place in each neighbourhood fires first and its waves take the
-- cells around it, so the picture becomes stacks of nested chevrons whose
-- spacing is the brightness of their leader. No frame memory.
--
-- Engine:
--   level    luma above black (or below white), a running box of 24 pixels
--            (16 at 720p, 8 at SD), 8 bits, averaged with the line above
--            (r_lv), then drawn toward mid grey by Camera
--   rate     inc = (R x (level + Floor)) >> 8, R from the slider over three
--            octaves, in this timing's lines
--   cell     r_c: clock 12 (bit 11 = full) | age 7 | per 7 | src 6
--              clock += inc until it is full
--              fire  = rested and (full or a neighbour fired a step ago)
--              on firing: per = age, age = 0, clock = 0, src = the cell's own
--              level (own clock) or the firing neighbour's src
--            interlaced timings take two such steps a line, so a firing still
--            spreads at 45 degrees; progressive timings pass the first step by
--   top      a field's first line starts every cell rested, its clock at a
--            fixed scatter
--   display  the pleat's phase = age x (16384 / per) by a table and one
--            multiply, held at the end when the cell is overdue, less the
--            Speed phase (mod 16384): the pleats roll down through the
--            stacks while the firings stay where they are. The phase draws
--            a ramp, a crest with a tail, two flat tones or a flat thin line. The picture's
--            level dims it (Shade). The colour runs between two palette
--            ends on src.
--   output   palette luma drawn toward black, [1 2 1] on Y, U and V
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it.
-- The avid is generated (parity-locked start, fixed-width end): g_avid is t4.
-- Latency: 32 clocks in every mode. processing_delay_clks = 32.
--
-- Register map:
--   registers_in(0)    K1 Rest     how long a cell rests after firing
--   registers_in(1)    K2 Floor    clock rate added everywhere: dark places fire too
--   registers_in(2)    K3 Shade    how much the picture's level dims the pleats
--   registers_in(3)    K4 Speed    the pleats roll down the stacks (at zero they stop on the firings)
--   registers_in(4)    K5 Palette  gold-blue / white / rose-teal / amber-violet /
--                                  lime-magenta / ice / fire / phosphor
--   registers_in(5)    K6 Camera   camera strength (the level toward mid grey)
--   registers_in(6)(0) S7  Look    Pleats / Lines
--   registers_in(6)(1) S8  Tone    Shaded / Two-tone
--   registers_in(6)(2) S9  Seeds   Bright / Dark
--   registers_in(6)(3) S10 Spread  Both / One Way
--   registers_in(6)(4) S11 Source  Video / Osc
--   registers_in(7)    P12 Rate    broad chevrons .. fine stacks
--   registers_in(8)    timing ID (3 downto 0)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture chevron of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 32;

    constant C_N_S : natural := 24;    -- sync ring   t2 -> t27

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

    -- 1 / per: min(16383, 16384 / per) to the nearest (age x this = the pleat's phase, 16384 a period)
    type t_rc is array (0 to 127) of unsigned(13 downto 0);
    function f_rc_init return t_rc is
        variable r : t_rc;
        variable q : natural;
    begin
        r(0) := to_unsigned(16383, 14);
        for p in 1 to 127 loop
            q := (32768 + p) / (2 * p);
            if q > 16383 then
                q := 16383;
            end if;
            r(p) := to_unsigned(q, 14);
        end loop;
        return r;
    end function;
    constant C_RC : t_rc := f_rc_init;

    -- palettes: the bright end's Y, U, V then the dim end's, 10 bits each (luma above black, chroma as
    -- offsets), all x 13/16
    type t_pal is array (0 to 7) of std_logic_vector(59 downto 0);
    constant C_PAL : t_pal := (
        0 => "100100010111010111010001011111011010010100101010001110010010",   -- gold / blue: 581 -163 95 / 421 168 -110
        1 => "101100100000000000000000000000101100100000000000000000000000",   -- white: 712 0 0 / 712 0 0
        2 => "011100001011111100110010111111011011011000001101111100101001",   -- rose / teal: 450 -13 191 / 438 55 -215
        3 => "011111000111000111110010011101010101100000110101000000100010",   -- amber / violet: 497 -225 157 / 344 212 34
        4 => "100100101111000101001110111111011001011100011100100011011110",   -- lime / magenta: 587 -236 -65 / 407 114 222
        5 => "101100100000000000000000000000010110110000110010011101111000",   -- ice: 712 0 0 / 364 201 -136
        6 => "100110010111000110010001001000010011100111011101010100100011",   -- fire: 613 -231 72 / 313 -139 291
        7 => "100111101011101100101110110111010110011111101011001100101110");  -- phosphor: 634 -78 -73 / 359 -84 -210

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_cell is array (0 to 2047) of std_logic_vector(31 downto 0);
    type t_lvl  is array (0 to 2047) of std_logic_vector(7 downto 0);
    type t_r16  is array (0 to 255) of std_logic_vector(15 downto 0);

    signal r_c  : t_cell := (others => (others => '0'));   -- the line of cells
    signal r_lv : t_lvl  := (others => (others => '0'));   -- the smoothed level of the line above
    signal r_rs : t_r16  := (others => (others => '0'));   -- syncs alignment
    signal r_bx : t_r16  := (others => (others => '0'));   -- the box's delay

    signal s_cq   : std_logic_vector(31 downto 0) := (others => '0');
    signal s_lq   : std_logic_vector(7 downto 0)  := (others => '0');
    signal s_rs_q : std_logic_vector(15 downto 0) := (others => '0');
    signal s_bq   : std_logic_vector(15 downto 0) := (others => '0');
    signal s_rcq  : unsigned(13 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_c  : signal is true;
    attribute no_rw_check of r_lv : signal is true;
    attribute no_rw_check of r_rs : signal is true;
    attribute no_rw_check of r_bx : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid     : std_logic_vector(3 downto 0) := (others => '0');
    signal s_sd      : std_logic := '0';
    signal s_two     : std_logic := '0';
    signal s_vc      : std_logic_vector(1 downto 0) := "00";   -- lines: 1080 / 720 / 576 / 480
    signal s_slow    : std_logic := '0';
    signal s_r50     : std_logic := '0';
    signal s_vstep_x : unsigned(2 downto 0) := (others => '0');
    signal s_vstep_y : unsigned(11 downto 0) := (others => '0');
    signal s_wm1     : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_boff    : unsigned(4 downto 0) := to_unsigned(21, 5);   -- box length - 3
    signal s_p0      : unsigned(6 downto 0) := to_unsigned(40, 7);   -- the top line's period
    signal s_lwd     : unsigned(2 downto 0) := to_unsigned(3, 3);    -- a two-tone line's weight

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
    signal s1_y, s2_y, s3_y, s4_y, s4_o : unsigned(9 downto 0) := (others => '0');
    signal s1_hs, s1_vs, s1_fn : std_logic := '0';
    signal s2_hs, s2_vs, s2_fn : std_logic := '0';
    signal s_av   : std_logic_vector(31 downto 5) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';
    signal s_vx   : unsigned(12 downto 0) := (others => '0');
    signal s_vy   : unsigned(18 downto 0) := (others => '0');
    signal s_o1, s_o2 : unsigned(11 downto 0) := (others => '0');
    signal s_wp, s_brp : unsigned(7 downto 0) := (others => '0');
    signal s_fc   : unsigned(9 downto 0) := (others => '0');
    signal s_first : std_logic := '1';

    -- level and rate
    signal s5_v   : unsigned(9 downto 0) := (others => '0');
    signal s_bo   : unsigned(9 downto 0) := (others => '0');
    signal s_sum  : unsigned(14 downto 0) := (others => '0');
    signal s_mean : unsigned(9 downto 0) := (others => '0');
    signal s_l8, s_lp, s_new : unsigned(7 downto 0) := (others => '0');
    signal s_la, s_lwa : unsigned(10 downto 0) := (others => '0');
    signal s_ca   : signed(11 downto 0) := (others => '0');
    signal s_cb   : signed(12 downto 0) := (others => '0');
    type t_le is array (11 to 23) of unsigned(7 downto 0);
    signal s_le   : t_le := (others => (others => '0'));
    signal s_lf   : unsigned(8 downto 0) := (others => '0');
    signal s_qa   : signed(15 downto 0) := (others => '0');
    signal s_qb   : signed(16 downto 0) := (others => '0');
    type t_inc is array (14 to 17) of unsigned(10 downto 0);
    signal s_inc  : t_inc := (others => (others => '0'));

    -- the cells
    signal s_cra, s_cwa : unsigned(10 downto 0) := (others => '0');
    signal s_lfs  : std_logic_vector(15 downto 0) := x"ACE1";
    signal s_cwd  : std_logic_vector(31 downto 0);
    -- t13 (right of the first step's window), t14 (its centre), t15 (left)
    signal s_cm_acc, s_cc_acc : unsigned(11 downto 0) := (others => '0');
    signal s_cm_age, s_cc_age : unsigned(6 downto 0) := (others => '0');
    signal s_cm_per, s_cc_per : unsigned(6 downto 0) := (others => '0');
    signal s_cm_src, s_cc_src, s_cl_src : unsigned(5 downto 0) := (others => '0');
    signal s_cc_z, s_cl_z : std_logic := '0';
    -- first step: t15 (half way), t16 (done: the right of the second step's window), t17 (centre), t18 (left)
    signal s_a_acc, s_b_acc, s_bc_acc : unsigned(11 downto 0) := (others => '0');
    signal s_a_age, s_b_age, s_bc_age : unsigned(6 downto 0) := (others => '0');
    signal s_a_per, s_b_per, s_bc_per : unsigned(6 downto 0) := (others => '0');
    signal s_a_src, s_a_car, s_b_src, s_bc_src, s_bl_src : unsigned(5 downto 0) := (others => '0');
    signal s_a_can, s_a_fn, s_bc_z, s_bl_z : std_logic := '0';
    -- second step: t18 (half way), t19 (done)
    signal s_d_acc, s_f_acc : unsigned(11 downto 0) := (others => '0');
    signal s_d_age, s_f_age : unsigned(6 downto 0) := (others => '0');
    signal s_d_per, s_f_per : unsigned(6 downto 0) := (others => '0');
    signal s_d_src, s_d_car, s_f_src : unsigned(5 downto 0) := (others => '0');
    signal s_d_can, s_d_fn : std_logic := '0';

    -- display
    type t_a7 is array (20 to 21) of unsigned(6 downto 0);
    signal s_age  : t_a7 := (others => (others => '0'));
    type t_s6 is array (20 to 24) of unsigned(5 downto 0);
    signal s_src  : t_s6 := (others => (others => '0'));
    signal s_rc   : signed(14 downto 0) := (others => '0');
    signal s_ya   : signed(18 downto 0) := (others => '0');
    signal s_yb   : signed(17 downto 0) := (others => '0');
    type t_thr is array (22 to 24) of unsigned(15 downto 0);
    signal s_thr  : t_thr := (others => (others => '0'));
    signal s_prod : unsigned(20 downto 0) := (others => '0');
    signal s_pq   : unsigned(13 downto 0) := (others => '0');
    signal s_v    : signed(8 downto 0) := (others => '0');
    signal s_ga, s_gb : signed(12 downto 0) := (others => '0');
    signal s_g8   : unsigned(7 downto 0) := (others => '0');
    signal s_ba, s_bb : signed(12 downto 0) := (others => '0');
    signal s_b8   : unsigned(7 downto 0) := (others => '0');
    signal s_t    : unsigned(5 downto 0) := (others => '0');
    signal s_ly1, s_ly2, s_lu1, s_lu2, s_lv1, s_lv2 : signed(13 downto 0) := (others => '0');
    signal s_yt, s_ut, s_vt : signed(10 downto 0) := (others => '0');
    signal s_oy1, s_oy2, s_ou1, s_ou2, s_ov1, s_ov2 : signed(14 downto 0) := (others => '0');
    signal s_yo, s_w1, s_w2, s_fy : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_uo, s_u1f, s_u2f, s_fu : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_vo, s_x1f, s_x2f, s_fv : unsigned(9 downto 0) := to_unsigned(512, 10);
    type t_sy is array (28 to 31) of std_logic_vector(2 downto 0);
    signal s_sy   : t_sy := (others => (others => '0'));

    ---------------------------------------------------------------------------
    -- Controls, once a field
    ---------------------------------------------------------------------------
    signal s_sq   : std_logic_vector(4 downto 1) := (others => '0');
    signal s_h1, s_h2, s_h5, s_h6, s_h12 : unsigned(9 downto 0) := (others => '0');
    signal s_k3, s_k4 : unsigned(9 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_g    : unsigned(8 downto 0) := (others => '0');
    signal s_pp   : unsigned(9 downto 0) := (others => '0');
    signal s_fl   : unsigned(6 downto 0) := (others => '0');
    signal s_sh   : unsigned(7 downto 0) := (others => '0');
    signal s_pw   : std_logic_vector(59 downto 0) := (others => '0');
    signal s_rf   : unsigned(5 downto 0) := (others => '0');
    signal s_rs0  : unsigned(5 downto 0) := (others => '0');
    signal s_rest : unsigned(6 downto 0) := to_unsigned(2, 7);
    signal s_stp  : unsigned(11 downto 0) := (others => '0');
    signal s_phi  : unsigned(13 downto 0) := (others => '0');
    signal s_r0   : unsigned(11 downto 0) := (others => '0');
    signal s_rr   : unsigned(9 downto 0) := (others => '0');
    signal s_rts  : signed(11 downto 0) := (others => '0');
    signal s_yc, s_uc, s_vcc, s_dy, s_du, s_dv : signed(10 downto 0) := (others => '0');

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
                when 0 | 4      => s_sd <= '1'; s_vc <= "11"; s_vstep_x <= "100"; s_wm1 <= to_unsigned(719, 11);    -- 480
                when 8 | 12     => s_sd <= '1'; s_vc <= "10"; s_vstep_x <= "100"; s_wm1 <= to_unsigned(719, 11);    -- 576
                when 5 | 6 | 14 => s_sd <= '0'; s_vc <= "01"; s_vstep_x <= "011"; s_wm1 <= to_unsigned(1279, 11);   -- 720p
                when others     => s_sd <= '0'; s_vc <= "00"; s_vstep_x <= "010"; s_wm1 <= to_unsigned(1919, 11);   -- 1080
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 8 | 1 | 2 | 10 => s_two <= '1';   -- interlaced: two steps a line
                when others             => s_two <= '0';
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 2 | 4 | 6 | 10 | 14 => s_slow <= '0'; s_r50 <= '0';   -- 60 fields
                when 1 | 5 | 8 | 12          => s_slow <= '0'; s_r50 <= '1';   -- 50
                when 11 | 3 | 9              => s_slow <= '1'; s_r50 <= '1';   -- 25, 24
                when others                  => s_slow <= '1'; s_r50 <= '0';   -- 30
            end case;
            -- the box's length (24 / 16 / 8 / 8 pixels) and the top line's period, by line class
            case s_vc is
                when "00"   => s_boff <= to_unsigned(21, 5); s_p0 <= to_unsigned(40, 7);
                when "01"   => s_boff <= to_unsigned(13, 5); s_p0 <= to_unsigned(27, 7);
                when "10"   => s_boff <= to_unsigned(5, 5);  s_p0 <= to_unsigned(21, 7);
                when others => s_boff <= to_unsigned(5, 5);  s_p0 <= to_unsigned(18, 7);
            end case;
            if s_two = '1' and s_sd = '0' then
                s_lwd <= to_unsigned(4, 3);
            elsif s_vc = "00" then
                s_lwd <= to_unsigned(3, 3);
            else
                s_lwd <= to_unsigned(2, 3);
            end if;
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
    -- Input side: latch, vertical blanking, Osc source, the level sample
    ---------------------------------------------------------------------------
    p_in : process(clk)
        variable v_go : std_logic;
        variable v_xp, v_yi, v_u1, v_u2 : unsigned(11 downto 0);
        variable v_t1 : unsigned(7 downto 0);
        variable v_t2 : unsigned(6 downto 0);
        variable v_d  : signed(11 downto 0);
        variable v_y  : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            -- t1 .. t4: input latch (only the luma is used) and its wait for the generated avid
            s1_y  <= unsigned(data_in.y);
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            s2_y  <= s1_y;
            s2_hs <= s1_hs;
            s2_vs <= s1_vs;
            s2_fn <= s1_fn;
            s3_y  <= s2_y;
            s4_y  <= s3_y;
            s_av(5) <= g_avid;
            for i in 6 to 31 loop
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

            -- a field's first line (held until that line has gone into the first step)
            if s_fld = '1' then
                s_first <= '1';
            elsif s_av(15) = '1' and s_av(14) = '0' then
                s_first <= '0';
            end if;

            -- virtual coordinates (1080-line units; x in half units) for the Osc source, a clock before g_avid
            v_go := '0';
            if (g_sel = '0' and g_rsr(0) = '1') or (g_sel = '1' and g_rsr(1) = '1') then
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
            s_o1 <= v_yi + resize(s_fc, 12);
            s_o2 <= v_yi - resize(s_fc & '0', 12);

            -- t4: the Osc source = two sets of slow diagonal bands
            v_xp := s_vx(12 downto 1);
            v_u1 := v_xp + s_o1;
            v_u2 := v_xp - s_o2;
            if v_u1(8) = '1' then v_t1 := not v_u1(7 downto 0); else v_t1 := v_u1(7 downto 0); end if;
            if v_u2(7) = '1' then v_t2 := not v_u2(6 downto 0); else v_t2 := v_u2(6 downto 0); end if;
            s4_o <= to_unsigned(64, 10) + resize(v_t1 & '0', 10) + resize(v_t2 & '0', 10);

            -- t5: the level sample: above black, or below white; nothing outside the line
            if s_sw(4) = '1' then
                v_y := s4_o;
            else
                v_y := s4_y;
            end if;
            if s_sw(2) = '1' then
                v_d := to_signed(940, 12) - signed(resize(v_y, 12));
            else
                v_d := signed(resize(v_y, 12)) - to_signed(64, 12);
            end if;
            if g_avid = '0' or v_d(11) = '1' then
                s5_v <= (others => '0');
            else
                s5_v <= unsigned(v_d(9 downto 0));
            end if;

            s_wp  <= s_wp + 1;
            s_brp <= s_wp - resize(s_boff, 8);
        end if;
    end process;

    p_rrs : process(clk)
    begin
        if rising_edge(clk) then
            r_rs(to_integer(s_wp)) <= "0000000000000" & s2_fn & s2_vs & s2_hs;
            s_rs_q <= r_rs(to_integer(s_wp - C_N_S));
        end if;
    end process;

    -- the box's delay: the sample that leaves the box comes back as s_bo, box length clocks after s5_v
    p_rbx : process(clk)
    begin
        if rising_edge(clk) then
            r_bx(to_integer(s_wp)) <= "000000" & std_logic_vector(s5_v);
            s_bq <= r_bx(to_integer(s_brp));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Level and rate
    ---------------------------------------------------------------------------
    p_rlv : process(clk)
    begin
        if rising_edge(clk) then
            if s_av(9) = '1' then
                r_lv(to_integer(s_lwa)) <= std_logic_vector(s_new);
            end if;
            s_lq <= r_lv(to_integer(s_la));
        end if;
    end process;

    p_lvl : process(clk)
        variable v_x  : unsigned(11 downto 0);
        variable v_a  : unsigned(14 downto 0);
        variable v_b  : unsigned(18 downto 0);
        variable v_m  : unsigned(10 downto 0);
        variable v_n  : unsigned(8 downto 0);
        variable v_d8 : signed(7 downto 0);
        variable v_c  : signed(17 downto 0);
        variable v_r  : signed(21 downto 0);
    begin
        if rising_edge(clk) then
            -- t6: the running box sum. It is emptied in every horizontal blanking (48 clocks without
            -- active video), so a wrong sample cannot stay in it.
            s_bo <= unsigned(s_bq(9 downto 0));
            if s_nav(10 downto 6) /= "00000" or s_nav(5 downto 4) = "11" then
                s_sum <= (others => '0');
            else
                s_sum <= s_sum + resize(s5_v, 15) - resize(s_bo, 15);
            end if;

            -- t7: the box's mean: / 24 as (sum / 8) x 85 / 256, / 16, / 8
            v_x := s_sum(14 downto 3);
            v_a := resize(v_x, 15) + shift_left(resize(v_x, 15), 2);
            v_b := resize(v_a, 19) + shift_left(resize(v_a, 19), 4) + 128;
            case s_vc is
                when "00"   => s_mean <= v_b(17 downto 8);
                when "01"   => s_mean <= s_sum(13 downto 4);
                when others => s_mean <= s_sum(12 downto 3);
            end case;

            -- t8: 8 bits (x 1.156, so an ordinary picture's white is the top); the line above beside it
            v_m := resize(s_mean, 11) + resize(s_mean(9 downto 3), 11) + resize(s_mean(9 downto 5), 11);
            if v_m(10) = '1' then
                s_l8 <= (others => '1');
            else
                s_l8 <= v_m(9 downto 2);
            end if;
            if s_av(6) = '1' then
                s_la <= s_la + 1;
            else
                s_la <= (others => '0');
            end if;
            s_lp <= unsigned(s_lq);

            -- t9: averaged with the line above
            v_n := resize(s_lp, 9) + resize(s_l8, 9) + 1;
            if s_first = '1' then
                s_new <= s_l8;
            else
                s_new <= v_n(8 downto 1);
            end if;
            if s_av(9) = '1' then
                s_lwa <= s_lwa + 1;
            else
                s_lwa <= (others => '0');
            end if;

            -- t10, t11: Camera draws the level toward mid grey
            v_d8    := signed(s_new);
            v_d8(7) := not s_new(7);
            s_ca <= f_mul(v_d8, s_g(3 downto 0));
            s_cb <= f_mul(v_d8, s_g(8 downto 4));
            v_c  := resize(s_ca, 18) + shift_left(resize(s_cb, 18), 4) + 128;
            s_le(11) <= unsigned(v_c(15 downto 8)) xor "10000000";
            for i in 12 to 23 loop
                s_le(i) <= s_le(i - 1);
            end loop;

            -- t12 .. t14: the clock's step = (R x (level + Floor)) >> 8
            s_lf <= resize(s_le(11), 9) + resize(s_fl, 9);
            s_qa <= f_mul(s_rts, s_lf(3 downto 0));
            s_qb <= f_mul(s_rts, s_lf(8 downto 4));
            v_r  := resize(s_qa, 22) + shift_left(resize(s_qb, 22), 4);
            s_inc(14) <= unsigned(v_r(18 downto 8));
            for i in 15 to 17 loop
                s_inc(i) <= s_inc(i - 1);
            end loop;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The cells: one write, one read, the read 8 pixels ahead
    ---------------------------------------------------------------------------
    s_cwd <= std_logic_vector(s_f_acc) & std_logic_vector(s_f_age) & std_logic_vector(s_f_per)
             & std_logic_vector(s_f_src);

    p_rc : process(clk)
    begin
        if rising_edge(clk) then
            if s_av(19) = '1' then
                r_c(to_integer(s_cwa)) <= s_cwd;
            end if;
            s_cq <= r_c(to_integer(s_cra));
        end if;
    end process;

    p_cell : process(clk)
        variable v_h  : unsigned(8 downto 0);
        variable v_fl, v_fr, v_can, v_sp, v_f : std_logic;
        variable v_sl, v_sr, v_car : unsigned(5 downto 0);
    begin
        if rising_edge(clk) then
            -- t11: read address = the pixel's column; t12 the memory's register; t13 fabric.
            -- On a field's first line every cell starts rested, its clock at a fixed scatter (0 .. 1/4).
            if s_av(11) = '1' then
                s_cra <= s_cra + 1;
            else
                s_cra <= (others => '0');
            end if;
            v_h := unsigned(s_lfs(8 downto 0) xor s_lfs(15 downto 7));
            if s_first = '1' then
                s_cm_acc <= "000" & v_h;
                s_cm_age <= (others => '1');
                s_cm_per <= s_p0;
                s_cm_src <= (others => '0');
            else
                s_cm_acc <= unsigned(s_cq(31 downto 20));
                s_cm_age <= unsigned(s_cq(19 downto 13));
                s_cm_per <= unsigned(s_cq(12 downto 6));
                s_cm_src <= unsigned(s_cq(5 downto 0));
            end if;
            if s_av(12) = '1' then
                s_lfs <= (s_lfs(0) xor s_lfs(2) xor s_lfs(3) xor s_lfs(5)) & s_lfs(15 downto 1);
            end if;
            if s_fld = '1' then
                s_lfs <= x"ACE1";
            end if;

            -- t14: the window's centre; t15: its left (a neighbour gives only "fired" and its src)
            s_cc_acc <= s_cm_acc;
            s_cc_age <= s_cm_age;
            s_cc_per <= s_cm_per;
            s_cc_src <= s_cm_src;
            if s_cm_age = 0 then s_cc_z <= '1'; else s_cc_z <= '0'; end if;
            s_cl_z   <= s_cc_z;
            s_cl_src <= s_cc_src;

            ---------------------------------------------------------------
            -- first step (interlaced timings; the others pass the cell through)
            ---------------------------------------------------------------
            -- t15: the clock; rested; a neighbour fired (none beyond the line's ends); its src
            v_fl := s_cl_z and s_av(15);
            v_fr := '0';
            if s_cm_age = 0 and s_av(13) = '1' and s_sw(3) = '0' then
                v_fr := '1';
            end if;
            v_sl := (others => '0');
            v_sr := (others => '0');
            if v_fl = '1' then v_sl := s_cl_src; end if;
            if v_fr = '1' then v_sr := s_cm_src; end if;
            if v_sl > v_sr then v_car := v_sl; else v_car := v_sr; end if;
            v_can := '0';
            if s_cc_age >= s_rest then
                v_can := '1';
            end if;
            if s_two = '1' then
                if s_cc_acc(11) = '1' then
                    s_a_acc <= s_cc_acc;
                else
                    s_a_acc <= s_cc_acc + resize(s_inc(14), 12);
                end if;
                s_a_can <= v_can;
                s_a_fn  <= (v_fl or v_fr) and v_can;
            else
                s_a_acc <= s_cc_acc;
                s_a_can <= '0';
                s_a_fn  <= '0';
            end if;
            s_a_age <= s_cc_age;
            s_a_per <= s_cc_per;
            s_a_src <= s_cc_src;
            s_a_car <= v_car;

            -- t16: fire or wait
            v_sp := s_a_acc(11) and s_a_can;
            v_f  := v_sp or s_a_fn;
            if v_f = '1' then
                s_b_acc <= (others => '0');
                s_b_age <= (others => '0');
                s_b_per <= s_a_age;
            else
                s_b_acc <= s_a_acc;
                if s_two = '1' and s_a_age /= 127 then
                    s_b_age <= s_a_age + 1;
                else
                    s_b_age <= s_a_age;
                end if;
                s_b_per <= s_a_per;
            end if;
            if v_sp = '1' then
                s_b_src <= s_le(15)(7 downto 2);
            elsif v_f = '1' then
                s_b_src <= s_a_car;
            else
                s_b_src <= s_a_src;
            end if;

            ---------------------------------------------------------------
            -- second step; t16 = the window's right, t17 its centre, t18 its left
            ---------------------------------------------------------------
            s_bc_acc <= s_b_acc;
            s_bc_age <= s_b_age;
            s_bc_per <= s_b_per;
            s_bc_src <= s_b_src;
            if s_b_age = 0 then s_bc_z <= '1'; else s_bc_z <= '0'; end if;
            s_bl_z   <= s_bc_z;
            s_bl_src <= s_bc_src;

            -- t18
            v_fl := s_bl_z and s_av(18);
            v_fr := '0';
            if s_b_age = 0 and s_av(16) = '1' and s_sw(3) = '0' then
                v_fr := '1';
            end if;
            v_sl := (others => '0');
            v_sr := (others => '0');
            if v_fl = '1' then v_sl := s_bl_src; end if;
            if v_fr = '1' then v_sr := s_b_src; end if;
            if v_sl > v_sr then v_car := v_sl; else v_car := v_sr; end if;
            v_can := '0';
            if s_bc_age >= s_rest then
                v_can := '1';
            end if;
            if s_bc_acc(11) = '1' then
                s_d_acc <= s_bc_acc;
            else
                s_d_acc <= s_bc_acc + resize(s_inc(17), 12);
            end if;
            s_d_can <= v_can;
            s_d_fn  <= (v_fl or v_fr) and v_can;
            s_d_age <= s_bc_age;
            s_d_per <= s_bc_per;
            s_d_src <= s_bc_src;
            s_d_car <= v_car;

            -- t19: the cell's new state (written back, and drawn)
            v_sp := s_d_acc(11) and s_d_can;
            v_f  := v_sp or s_d_fn;
            if v_f = '1' then
                s_f_acc <= (others => '0');
                s_f_age <= (others => '0');
                s_f_per <= s_d_age;
            else
                s_f_acc <= s_d_acc;
                if s_d_age /= 127 then
                    s_f_age <= s_d_age + 1;
                else
                    s_f_age <= s_d_age;
                end if;
                s_f_per <= s_d_per;
            end if;
            if v_sp = '1' then
                s_f_src <= s_le(18)(7 downto 2);
            elsif v_f = '1' then
                s_f_src <= s_d_car;
            else
                s_f_src <= s_d_src;
            end if;
            if s_av(19) = '1' then
                s_cwa <= s_cwa + 1;
            else
                s_cwa <= (others => '0');
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Display and output
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_p   : signed(21 downto 0);
        variable v_ta, v_tb : unsigned(15 downto 0);
        variable v_cr  : std_logic;
        variable v_d8  : unsigned(7 downto 0);
        variable v_v   : unsigned(7 downto 0);
        variable v_nl  : signed(8 downto 0);
        variable v_g   : signed(17 downto 0);
        variable v_t7  : unsigned(6 downto 0);
        variable v_l   : signed(17 downto 0);
        variable v_o   : signed(19 downto 0);
        variable v_c   : signed(10 downto 0);
        variable v_s   : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- t20, t21: 16384 / per (the table's register, then fabric); the cell waits beside it
            s_rcq <= C_RC(to_integer(s_f_per));
            s_rc  <= signed(resize(s_rcq, 15));
            s_age(20) <= s_f_age;
            s_age(21) <= s_age(20);
            s_src(20) <= s_f_src;
            for i in 21 to 24 loop
                s_src(i) <= s_src(i - 1);
            end loop;

            -- t22, t23: the pleat's phase = age x (16384 / per). Beside it the crest's width as a phase:
            -- 2 lines, or a two-tone line's weight (2 .. 4 lines), x (16384 / per), one add
            s_ya <= f_mul(s_rc, s_age(21)(3 downto 0));
            s_yb <= f_mul(s_rc, s_age(21)(6 downto 4));
            v_ta := resize(unsigned(s_rc(13 downto 0)) & '0', 16);
            v_tb := (others => '0');
            if s_sw(1) = '1' then
                if s_lwd = 4 then
                    v_ta := resize(unsigned(s_rc(13 downto 0)) & "00", 16);
                elsif s_lwd = 3 then
                    v_tb := resize(unsigned(s_rc(13 downto 0)), 16);
                end if;
            end if;
            s_thr(22) <= v_ta + v_tb;
            s_thr(23) <= s_thr(22);
            s_thr(24) <= s_thr(23);
            v_p  := resize(s_ya, 22) + shift_left(resize(s_yb, 22), 4);
            s_prod <= unsigned(v_p(20 downto 0));

            -- t24: held at the period's end when the cell is overdue, then less the Speed phase (mod 16384)
            if s_prod(20 downto 14) /= "0000000" then
                s_pq <= not s_phi;
            else
                s_pq <= s_prod(13 downto 0) - s_phi;
            end if;

            -- t25: the pleat's value, 0 .. 255
            v_cr := '0';
            if resize(s_pq, 16) < s_thr(24) then
                v_cr := '1';
            end if;
            v_d8 := s_pq(13 downto 6);
            v_d8 := v_d8 - resize(v_d8(7 downto 3), 8) - resize(v_d8(7 downto 5), 8);
            if s_sw(1) = '1' then
                if s_sw(0) = '1' then
                    -- Lines, two-tone: only the firing, a flat line 2 .. 4 lines thick on black
                    if v_cr = '1' then v_v := to_unsigned(255, 8); else v_v := to_unsigned(10, 8); end if;
                else
                    -- Pleats, two-tone: half and half
                    if s_pq(13) = '0' then v_v := to_unsigned(242, 8); else v_v := to_unsigned(15, 8); end if;
                end if;
            elsif v_cr = '1' then
                v_v := to_unsigned(255, 8);
            elsif s_sw(0) = '1' then
                -- Lines: a crest with a tail a quarter of the period long
                if s_pq(13 downto 4) > 245 then
                    v_v := to_unsigned(10, 8);
                else
                    v_v := not s_pq(11 downto 4);
                end if;
            else
                -- Pleats: a ramp over the whole period, 255 down to 38
                v_v := not v_d8;
            end if;
            s_v <= signed(resize(v_v, 9));

            -- t24, t25: how much the picture's level dims it: 255 - ((255 - min(255, 2 x level)) x Shade >> 8)
            if s_le(23)(7) = '1' then
                v_nl := (others => '0');
            else
                v_nl := signed(resize(unsigned(not s_le(23)(6 downto 0)), 8)) & '1';
            end if;
            s_ga <= f_mul(v_nl, s_sh(3 downto 0));
            s_gb <= f_mul(v_nl, s_sh(7 downto 4));
            v_g  := resize(s_ga, 18) + shift_left(resize(s_gb, 18), 4);
            s_g8 <= not unsigned(v_g(15 downto 8));

            -- t26, t27: brightness = value x dim >> 8
            s_ba <= f_mul(s_v, s_g8(3 downto 0));
            s_bb <= f_mul(s_v, s_g8(7 downto 4));
            v_g  := resize(s_ba, 18) + shift_left(resize(s_bb, 18), 4);
            s_b8 <= unsigned(v_g(15 downto 8));

            -- t25: where between the palette's two ends: 2 x src - 24, held to 0 .. 63
            v_t7 := (s_src(24) & '0') - 24;
            if s_src(24) < 12 then
                s_t <= (others => '0');
            elsif s_src(24) >= 44 then
                s_t <= (others => '1');
            else
                s_t <= v_t7(5 downto 0);
            end if;

            -- t26, t27: the colour = dim end + ((bright end - dim end) x t + 32) >> 6
            s_ly1 <= f_mul(s_dy, s_t(2 downto 0));
            s_ly2 <= f_mul(s_dy, s_t(5 downto 3));
            s_lu1 <= f_mul(s_du, s_t(2 downto 0));
            s_lu2 <= f_mul(s_du, s_t(5 downto 3));
            s_lv1 <= f_mul(s_dv, s_t(2 downto 0));
            s_lv2 <= f_mul(s_dv, s_t(5 downto 3));
            v_l  := resize(s_ly1, 18) + shift_left(resize(s_ly2, 18), 3) + 32;
            s_yt <= s_yc + v_l(16 downto 6);
            v_l  := resize(s_lu1, 18) + shift_left(resize(s_lu2, 18), 3) + 32;
            s_ut <= s_uc + v_l(16 downto 6);
            v_l  := resize(s_lv1, 18) + shift_left(resize(s_lv2, 18), 3) + 32;
            s_vt <= s_vcc + v_l(16 downto 6);

            -- t28, t29: colour x brightness >> 8; black / neutral outside the line
            s_oy1 <= f_mul(s_yt, s_b8(3 downto 0));
            s_oy2 <= f_mul(s_yt, s_b8(7 downto 4));
            s_ou1 <= f_mul(s_ut, s_b8(3 downto 0));
            s_ou2 <= f_mul(s_ut, s_b8(7 downto 4));
            s_ov1 <= f_mul(s_vt, s_b8(3 downto 0));
            s_ov2 <= f_mul(s_vt, s_b8(7 downto 4));
            if s_av(28) = '0' then
                s_yo <= to_unsigned(64, 10);
                s_uo <= to_unsigned(512, 10);
                s_vo <= to_unsigned(512, 10);
            else
                v_o  := resize(s_oy1, 20) + shift_left(resize(s_oy2, 20), 4);
                s_yo <= to_unsigned(64, 10) + unsigned(v_o(17 downto 8));
                v_o  := resize(s_ou1, 20) + shift_left(resize(s_ou2, 20), 4);
                v_c  := to_signed(512, 11) + v_o(18 downto 8);
                s_uo <= unsigned(v_c(9 downto 0));
                v_o  := resize(s_ov1, 20) + shift_left(resize(s_ov2, 20), 4);
                v_c  := to_signed(512, 11) + v_o(18 downto 8);
                s_vo <= unsigned(v_c(9 downto 0));
            end if;

            -- t31: [1 2 1] / 4 on Y, U, V
            s_w1 <= s_yo;
            s_w2 <= s_w1;
            v_s  := resize(s_yo, 12) + resize(s_w1 & '0', 12) + resize(s_w2, 12) + 2;
            s_fy <= v_s(11 downto 2);
            s_u1f <= s_uo;
            s_u2f <= s_u1f;
            v_s  := resize(s_uo, 12) + resize(s_u1f & '0', 12) + resize(s_u2f, 12) + 2;
            s_fu <= v_s(11 downto 2);
            s_x1f <= s_vo;
            s_x2f <= s_x1f;
            v_s  := resize(s_vo, 12) + resize(s_x1f & '0', 12) + resize(s_x2f, 12) + 2;
            s_fv <= v_s(11 downto 2);

            -- syncs: ring out t27
            s_sy(28) <= s_rs_q(2 downto 0);
            for i in 29 to 31 loop
                s_sy(i) <= s_sy(i - 1);
            end loop;

            -- t32: gate (inside the program U is Cb and V is Cr; the hardware has them the other way round)
            if s_av(31) = '1' then
                s_out.y <= std_logic_vector(s_fy);
                s_out.u <= std_logic_vector(s_fv);
                s_out.v <= std_logic_vector(s_fu);
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= s_av(31);
            s_out.field_n <= s_sy(31)(2);
            s_out.vsync_n <= s_sy(31)(1);
            s_out.hsync_n <= s_sy(31)(0);
        end if;
    end process;

    data_out <= s_out;

    ---------------------------------------------------------------------------
    -- Controls: taken once a field in vertical blanking, one small step a clock
    ---------------------------------------------------------------------------
    p_fld : process(clk)
        variable v_k  : unsigned(9 downto 0);
        variable v_st : unsigned(11 downto 0);
        variable v_ph : unsigned(14 downto 0);
        variable v_m9 : unsigned(8 downto 0);
        variable v_rf : unsigned(9 downto 0);
        variable v_r  : unsigned(9 downto 0);
        variable v_rr : unsigned(11 downto 0);
        variable v_rt : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            s_sq <= s_sq(3 downto 1) & s_fld;

            -- step 0: the controls (the ones that move the whole pattern are held against pot noise)
            if s_fld = '1' then
                v_k := unsigned(registers_in(7));
                if f_move(v_k, s_h12) then
                    s_h12 <= v_k;
                end if;
                v_k := unsigned(registers_in(0));
                if f_move(v_k, s_h1) then
                    s_h1 <= v_k;
                end if;
                v_k := unsigned(registers_in(1));
                if f_move(v_k, s_h2) then
                    s_h2 <= v_k;
                end if;
                v_k := unsigned(registers_in(4));
                if f_move(v_k, s_h5) then
                    s_h5 <= v_k;
                end if;
                v_k := unsigned(registers_in(5));
                if f_move(v_k, s_h6) then
                    s_h6 <= v_k;
                end if;
                s_k3 <= unsigned(registers_in(2));
                s_k4 <= unsigned(registers_in(3));
                s_sw <= registers_in(6)(4 downto 0);
                if s_slow = '1' then
                    s_fc <= s_fc + 2;
                else
                    s_fc <= s_fc + 1;
                end if;
            end if;

            -- step 1: Camera as a gain 0 .. 256; the slider's place in three octaves; Floor, Shade, the
            -- palette's row; Rest in lines at 1080 (2 .. 40); the Speed step: up to 1/16 of a
            -- period a field at 60 fields, the same pace at the other rates, nothing below 8 counts
            if s_sq(1) = '1' then
                s_g  <= resize(s_h6(9 downto 2), 9) + resize(s_h6(9 downto 9), 9);
                s_pp <= s_h12 - resize(s_h12(9 downto 2), 10);
                s_fl <= s_h2(9 downto 3);
                s_sh <= s_k3(9 downto 2);
                s_pw <= C_PAL(to_integer(s_h5(9 downto 7)));
                s_rf <= to_unsigned(2, 6) + resize(s_h1(9 downto 5), 6) + resize(s_h1(9 downto 7), 6);
                if s_k4(9 downto 3) = "0000000" then
                    v_st := (others => '0');
                else
                    v_st := resize(s_k4, 12);
                end if;
                if s_slow = '1' then
                    v_st := shift_left(v_st, 1);
                end if;
                if s_r50 = '1' then
                    s_stp <= v_st + resize(v_st(11 downto 2), 12);
                else
                    s_stp <= v_st;
                end if;
            end if;

            -- step 2: the rate before scaling, 256 .. 2048; the palette's ends and their differences;
            -- the Speed phase; Rest in this timing's lines (x 1, 11/16, 9/16, 7/16)
            if s_sq(2) = '1' then
                v_m9 := '1' & s_pp(7 downto 0);
                case s_pp(9 downto 8) is
                    when "00"   => s_r0 <= resize(v_m9, 12);
                    when "01"   => s_r0 <= resize(v_m9 & '0', 12);
                    when "10"   => s_r0 <= resize(v_m9 & "00", 12);
                    when others => s_r0 <= v_m9 & "000";
                end case;
                s_yc  <= signed(resize(unsigned(s_pw(29 downto 20)), 11));
                s_uc  <= resize(signed(s_pw(19 downto 10)), 11);
                s_vcc <= resize(signed(s_pw(9 downto 0)), 11);
                s_dy  <= signed(resize(unsigned(s_pw(59 downto 50)), 11)) - signed(resize(unsigned(s_pw(29 downto 20)), 11));
                s_du  <= resize(signed(s_pw(49 downto 40)), 11) - resize(signed(s_pw(19 downto 10)), 11);
                s_dv  <= resize(signed(s_pw(39 downto 30)), 11) - resize(signed(s_pw(9 downto 0)), 11);
                -- the Speed phase. With Speed at zero it runs on to the next whole period and stays there,
                -- so a still picture always has its crests on the firings.
                if s_stp /= 0 then
                    s_phi <= s_phi + resize(s_stp, 14);
                elsif s_phi /= 0 then
                    v_ph := resize(s_phi, 15) + 512;
                    if v_ph(14) = '1' then
                        s_phi <= (others => '0');
                    else
                        s_phi <= v_ph(13 downto 0);
                    end if;
                end if;
                v_rf := resize(s_rf, 10);
                case s_vc is
                    when "00"   => v_r := shift_left(v_rf, 4);
                    when "01"   => v_r := shift_left(v_rf, 3) + shift_left(v_rf, 1) + v_rf;
                    when "10"   => v_r := shift_left(v_rf, 3) + v_rf;
                    when others => v_r := shift_left(v_rf, 3) - v_rf;
                end case;
                s_rs0 <= v_r(9 downto 4);
            end if;

            -- step 3: 15/64 of it: 60 .. 480 (a clock of 2048 fills in 4.3 .. 34 steps at white)
            if s_sq(3) = '1' then
                s_rr <= resize(s_r0(11 downto 2), 10) - resize(s_r0(11 downto 6), 10);
                -- never under 2 steps: at 1 a firing bounces between two neighbours for ever
                if s_rs0(5 downto 1) = "00000" then
                    s_rest <= to_unsigned(2, 7);
                else
                    s_rest <= resize(s_rs0, 7);
                end if;
            end if;

            -- step 4: in this timing's lines (x 1, 1.5, 1.875, 2.25)
            if s_sq(4) = '1' then
                v_rr := resize(s_rr, 12);
                case s_vc is
                    when "00"   => v_rt := v_rr;
                    when "01"   => v_rt := v_rr + shift_right(v_rr, 1);
                    when "10"   => v_rt := shift_left(v_rr, 1) - shift_right(v_rr, 3);
                    when others => v_rt := shift_left(v_rr, 1) + shift_right(v_rr, 2);
                end case;
                s_rts <= signed(v_rt);
            end if;
        end if;
    end process;

end architecture;
