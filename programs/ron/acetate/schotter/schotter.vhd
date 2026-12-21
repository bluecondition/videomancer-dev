-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Schotter v0.1.1 -- Acetate: Georg Nees's plotter drawing Schotter (1968) in coloured film.  A wall of square panes,
-- each row its own film colour, mirrored about the centre line: in perfect order at the top, each row further down
-- more turned and knocked out of place, so loose panes overlap and the colour deepens where they pile up.  The
-- slider is how far the disorder has reached; loose panes rock slowly on their own clocks.
--
--   K1  Size       Huge / Large / Medium / Small panes (2 x 3, 3 x 4, 4 x 5, 5 x 6 a side)
--   K2  Turn       the most a loose pane turns, 0 .. 100 degrees
--   K3  Scatter    how far a loose pane slides, 0 .. 1 pane
--   K4  Colour     Dusk / Garden / Ember / Ice / Neon / Prism
--   K5  Speed      the rocking, 0.25 .. 4 x (periods 6 .. 14 s at 1 x)
--   K6  Camera     each pane's light against the wall's mean: brighter loosens, darker tightens (Video);
--                  or a slow wave (Osc)
--   S7  Tint       Off / On: the same relative light moves each pane along the film set, either way
--   S8  From       End (the disorder grows down the wall) / Middle (out from the middle)
--   S9  Blend      Gel / Light      S10 Edge  Clean / Leaded      S11 Source  Video / Osc
--   P12 DISORDER   0 = a clean grid, 100 % = every pane loose
--
-- Engine (Soliton's, from Bouquet's: schotter_ve.vhd, schotter.py assembles its program):
--   per field: the vector engine.  Started at the vblank zone, its geometry pass writes the shape table (16 words a
--     lane: one lane is one pane, its four corners E, B, B', E' in real px Q2, its two edge slopes as floats, its
--     film word with the sign each side needs), then it computes the next field's panes while the picture shows:
--     the light over each pane (the camera words below), the looseness, the pose (closed form: a hash per pane and
--     three slow sines), the corners.
--   per line (the NEXT row, while the current one shows, into the idle bank of a two-bank buffer of 2-px cells,
--     right half only: the left half is its mirror): one window of four 4-clock slots per lane (lane 31 first, then
--     0 .. 30): the pane's sides E-E', E-B, B-B' and E'-B' (Soliton's diagonal slot, its P0 word moved to E'); each
--     slot one primitive through the evaluator (ev0 .. ev12, a stage every 4 clocks):
--       ev0   the end's row offset dy, the mode            ev1  the slope float {e, m}, dm
--       ev2..5 dy x m (12-bit m, radix-8 Booth digits, one adder a clock); the row test
--       ev6   >> (14 - e), clamped     ev7 .. ev9  the crossing     ev10 the deposit
--     deposits: x from the centre (a left-half deposit folds over as its one's complement and subtracts), the film
--     word (three signed 8-bit densities, R G B) split across two cells by its 1/4-cell position; one
--     read-modify-write unit, a cell a clock, forwarded from the ones before; a deposit at or past the half's last
--     cell lands whole in that cell; the keyline flag on the cell, and on the next only when part of the edge is
--     there.
--   per pixel: cell sums (mod 1024 per channel, left half backward, right half forward; the word is cleared on
--     the second read), Gel = 10^-d (sky tint added) or Light = 1 - 10^-d, each cell's value on both its pixels,
--     the matrix (two-term coefficients), the keyer (Leaded: deposit flags across, an 8-bit film hash against the
--     row above down), output conditioning and the blanking gate (Fountain's shell: generated parity-locked avid,
--     one latency 20).
--   camera: per field, the source's luma (top 6 bits) on a grid mirror-symmetric about the centre (32 px x 16 lines;
--     SD 16 x 8), summed with a count into the word pair of the pane whose home cell holds the sample (one block
--     RAM, two banks by field: a read-modify-write per sample); the engine reads last field's bank word by word.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.schotter_pkg.all;
use work.all;

architecture schotter of program_top is
    constant C_LAT : integer := 20;   -- = processing_delay_clks (the syncs; the picture's own avid is av(C_AV))
    constant C_AV  : integer := 14;   -- generated avid (6 after the source's) + 14 = the source avid + 20

    attribute no_rw_check : boolean;

    -- 3 x 10-bit channels: a + d + c per channel (d already inverted for a subtraction, c its carry-in)
    function f_adds30(a, b : std_logic_vector(29 downto 0); c : std_logic) return std_logic_vector is
        variable v_r : std_logic_vector(29 downto 0);
        variable v_x, v_y, v_t : unsigned(10 downto 0);
    begin
        for ch in 0 to 2 loop
            v_x := unsigned(a(10 * ch + 9 downto 10 * ch)) & '1';
            v_y := unsigned(b(10 * ch + 9 downto 10 * ch)) & c;
            v_t := v_x + v_y;
            v_r(10 * ch + 9 downto 10 * ch) := std_logic_vector(v_t(10 downto 1));
        end loop;
        return v_r;
    end function;

    -- (the range tests as bit tests, not comparators: no carry chain in front of the 3 dm adder)
    function f_clamp15(v : signed(17 downto 0)) return signed is
    begin
        if v(17) = '0' and v(16 downto 14) /= "000" then return to_signed(16383, 15);
        elsif v(17) = '1' and v(16 downto 14) /= "111" then return to_signed(-16384, 15);
        else return v(14 downto 0); end if;
    end function;

    ---------------------------------------------------------------------------
    -- [A] timing / zone / width / rows
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_cls  : integer range 0 to 7 := 0;
    signal s_sd, s_slow : std_logic := '0';
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(11 downto 0) := (others => '0');
    signal s_avq  : std_logic := '0';
    signal s_avr  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);
    signal s_nc   : unsigned(9 downto 0) := to_unsigned(480, 10);      -- cells a half (W / 4)
    signal s_row  : unsigned(10 downto 0) := (others => '0');          -- active lines begun this field

    -- [A] generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(4 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_start : std_logic := '0';

    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_hsync_sr : t_bit_shift := (others => '1');
    signal s_vsync_sr : t_bit_shift := (others => '1');
    signal av : std_logic_vector(0 to C_LAT) := (others => '0');   -- av(k) = the generated avid k clocks back

    -- [B] switches (field latched), the size and the colour zones (the engine glides K2 / K3 / P12)
    signal s_s7, s_s8, s_light, s_lead, s_src : std_logic := '0';
    signal s_sz   : unsigned(1 downto 0) := "11";
    signal s_pal  : unsigned(2 downto 0) := to_unsigned(3, 3);
    signal s_palo : unsigned(6 downto 0) := to_unsigned(36, 7);        -- 12 x the set (the engine's film offset)

    ---------------------------------------------------------------------------
    -- [C] the vector engine and its memories
    signal ve_rst, ve_go : std_logic := '0';
    signal ve_held : std_logic := '1';
    signal ve_pidx : unsigned(4 downto 0);
    signal ve_pdata : std_logic_vector(23 downto 0) := (others => '0');
    signal ve_owe, ve_stwe, ve_gend, ve_geo, ve_wait : std_logic;
    signal ve_oidx : unsigned(1 downto 0);
    signal ve_odata : std_logic_vector(23 downto 0);
    signal ve_stwa : unsigned(8 downto 0);
    signal ve_stwd : std_logic_vector(31 downto 0);
    signal s_wdc  : unsigned(3 downto 0) := (others => '0');
    signal s_wsaw : std_logic := '0';
    signal s_gok  : std_logic := '0';                                  -- the shape table is whole

    type t_st is array (0 to 511) of std_logic_vector(31 downto 0);
    signal st_ram : t_st := (others => (others => '0'));
    attribute no_rw_check of st_ram : signal is true;
    signal st_ra  : unsigned(8 downto 0) := (others => '0');
    signal st_q, st_qr : std_logic_vector(31 downto 0) := (others => '0');

    -- [S] camera: the grid (from the engine's OUT 0 .. 2), the row tracker, the sample pipe, the word RAM
    signal c_en   : std_logic := '0';                                  -- the engine has written the grid
    signal c_ppx, c_ppl, c_r1 : unsigned(10 downto 0) := (others => '0');
    signal c_cols, c_rows : unsigned(2 downto 0) := (others => '0');
    signal c_b1, c_b2, c_b3, c_b4 : unsigned(11 downto 0) := (others => '0');
    signal c_line, c_nb : unsigned(10 downto 0) := (others => '0');
    signal c_fall, c_eq, c_nl : std_logic := '0';                      -- the avid fall, the row tests (a clock ahead)
    signal c_row  : unsigned(2 downto 0) := (others => '0');
    signal c_rb   : unsigned(4 downto 0) := (others => '0');           -- the row's first lane (row x cols)
    signal c_lok  : std_logic := '0';                                  -- a sample line
    signal c_half : unsigned(11 downto 0) := (others => '0');
    signal c_bank : std_logic := '0';                                  -- the bank the samples go to
    signal c_v1, c_v2, c_v3 : std_logic := '0';
    signal c_y1, c_y2, c_y3, c_ya : unsigned(5 downto 0) := (others => '0');
    signal c_k1   : unsigned(11 downto 0) := (others => '0');
    signal c_d2   : unsigned(11 downto 0) := (others => '0');
    signal c_col3 : unsigned(2 downto 0) := (others => '0');
    signal c_s    : std_logic_vector(1 to 4) := (others => '0');        -- a sample's read-modify-write clocks
    signal c_ln   : unsigned(4 downto 0) := (others => '0');
    signal c_cp   : unsigned(5 downto 0) := (others => '0');           -- the engine's pointer (OUT 3)
    signal c_ra   : unsigned(6 downto 0) := (others => '0');
    signal c_rv, c_rv2 : std_logic := '0';                             -- the read is the engine's
    signal c_rq   : std_logic_vector(15 downto 0) := (others => '0');
    signal c_hold : std_logic_vector(15 downto 0) := (others => '0');
    signal c_sum, c_cnt : unsigned(15 downto 0) := (others => '0');
    signal c_we   : std_logic := '0';
    signal c_wa   : unsigned(6 downto 0) := (others => '0');
    signal c_wd   : std_logic_vector(15 downto 0) := (others => '0');
    type t_cam is array (0 to 127) of std_logic_vector(15 downto 0);
    signal cam_ram : t_cam := (others => (others => '0'));
    attribute no_rw_check of cam_ram : signal is true;

    ---------------------------------------------------------------------------
    -- [E] line engine: sequencer, reads
    signal le_run : std_logic := '0';
    signal le_k   : unsigned(5 downto 0) := (others => '0');           -- the lane (63 = lane 31 first, then 0 .. 30)
    signal le_c   : unsigned(5 downto 0) := (others => '0');           -- the window's clock
    constant C_LW : integer := 15;                                     -- window length - 1 (four 4-clock slots)
    constant C_NS : integer := 4;
    signal le_y4  : signed(15 downto 0) := (others => '0');            -- the row's centre, real lines Q2
    signal le_r0  : std_logic := '0';                                  -- row 0 prepared this field
    signal le_kick : std_logic := '0';
    signal e_lpar : std_logic := '0';                                  -- the bank the line engine writes
    signal it_v  : std_logic_vector(1 to 3) := (others => '0');        -- slot issue tags
    type t_u4a is array (1 to 3) of unsigned(3 downto 0);
    signal it_s  : t_u4a := (others => (others => '0'));
    signal it_p  : std_logic_vector(1 to 3) := (others => '0');

    -- [E] evaluator (slot modes)
    constant M_SEG  : unsigned(2 downto 0) := "001";
    constant M_DISC : unsigned(2 downto 0) := "010";
    constant M_EDGE : unsigned(2 downto 0) := "011";
    constant M_PIN  : unsigned(2 downto 0) := "110";                   -- the spine
    signal ev     : std_logic_vector(1 to 12) := (others => '0');      -- a slot at ev0 + k
    signal r9_ok  : std_logic := '0';                                  -- ev9: the span is live
    signal ev0    : std_logic;                                         -- a slot's P0 lands
    signal r_d0, r_d1 : signed(16 downto 0) := (others => '0');
    signal r_x0, r_x1 : signed(15 downto 0) := (others => '0');
    signal r_s    : unsigned(3 downto 0) := (others => '0');
    signal e0_md  : unsigned(2 downto 0) := (others => '0');            -- ev0's mode and P0 select, decoded a
    signal e0_ps  : std_logic_vector(1 downto 0) := (others => '0');    -- clock early from the iterator
    signal r_cx   : std_logic := '0';
    signal r_fs   : std_logic_vector(12 downto 0) := (others => '0');  -- slope bits & a Booth guard, up 3 a clock
    signal r_fe   : unsigned(3 downto 0) := (others => '0');            -- the slope's exponent
    signal r_hw   : unsigned(15 downto 0) := (others => '0');
    signal r_w    : std_logic_vector(23 downto 0) := (others => '0');
    signal r_rx, r_ry : unsigned(7 downto 0) := (others => '0');
    signal r_md, r4_md, r8_md : unsigned(2 downto 0) := (others => '0');
    signal r_c, r_vy, r7_c, r7_vy : std_logic := '0';
    signal r7_w   : std_logic_vector(23 downto 0) := (others => '0');
    signal r_e    : unsigned(3 downto 0) := (others => '0');
    signal r_dm   : signed(14 downto 0) := (others => '0');
    signal r_dm3  : signed(16 downto 0) := (others => '0');            -- 3 dm, for the Booth digits
    signal r_acc  : signed(26 downto 0) := (others => '0');
    signal r_ps   : signed(15 downto 0) := (others => '0');
    signal r_g, r_h, r_l, r_r : signed(17 downto 0) := (others => '0');
    signal r_al, r_ar, r_xl, r_xr : signed(17 downto 0) := (others => '0');
    signal pd_v, pd_neg : std_logic := '0';
    signal pd_x   : signed(17 downto 0) := (others => '0');

    -- [D] deposits: dq (a deposit, two clocks), P1 .. P3, the cell writes
    signal dq_v, dq_neg : std_logic := '0';
    signal dq_x   : signed(17 downto 0) := (others => '0');
    signal dq_w   : std_logic_vector(23 downto 0) := (others => '0');
    signal dq_ld  : std_logic := '0';                                  -- dq holds a new deposit
    signal dp     : std_logic_vector(2 to 5) := (others => '0');
    signal p1_v, p1_ng : std_logic := '0';
    signal p1_c   : unsigned(9 downto 0) := (others => '0');
    signal p1_f   : unsigned(1 downto 0) := (others => '0');
    signal p1_e   : std_logic_vector(23 downto 0) := (others => '0');
    signal p1_fn, p2_fn, p3_fn : std_logic := '0';                     -- part of the edge in the next cell
    signal p2_v, p2_ng : std_logic := '0';
    signal p2_c   : unsigned(9 downto 0) := (others => '0');
    signal p2_e, p2_w1 : std_logic_vector(23 downto 0) := (others => '0');
    signal p3_v, p3_ng, p3_ok0, p3_ok1 : std_logic := '0';
    signal p3_c   : unsigned(8 downto 0) := (others => '0');
    signal p3_d0, p3_d1 : std_logic_vector(29 downto 0) := (others => '0');
    signal s_nc1  : unsigned(9 downto 0) := to_unsigned(479, 10);      -- NC - 1

    -- [D] read-modify-write (one cell a clock): 1 address, 2 EBR data, 3 fabric + sum, 4 write
    signal u1_v, u2_v, u3_v, u4_v, u5_v : std_logic := '0';
    signal u1_a, u2_a, u3_a, u4_a, u5_a : unsigned(8 downto 0) := (others => '0');
    signal u1_d, u2_d, u3_d : std_logic_vector(29 downto 0) := (others => '0');
    signal u1_s, u2_s, u3_s : std_logic := '0';
    signal u1_fl, u2_fl, u3_fl : std_logic := '0';                    -- the write sets the keyline flag
    signal u_m1, u_m2, u_m3 : std_logic := '0';
    signal u_qf   : std_logic_vector(30 downto 0) := (others => '0');
    signal u_we   : std_logic := '0';
    signal u_wa   : unsigned(8 downto 0) := (others => '0');
    signal u_wd, u_wd2, u_wd3 : std_logic_vector(30 downto 0) := (others => '0');

    -- the cell buffer: two banks of 512 cells (31 bits: B G R x 10, the deposit flag)
    type t_cb is array (0 to 511) of std_logic_vector(30 downto 0);
    signal cb0, cb1 : t_cb := (others => (others => '0'));
    attribute no_rw_check of cb0 : signal is true;
    attribute no_rw_check of cb1 : signal is true;
    signal cb0_ra, cb1_ra, cb0_wa, cb1_wa : unsigned(8 downto 0);
    signal cb0_wd, cb1_wd : std_logic_vector(30 downto 0);
    signal cb0_we, cb1_we : std_logic;
    signal cb0_q, cb1_q : std_logic_vector(30 downto 0) := (others => '0');
    signal z_swe : std_logic := '0';
    signal z_swa : unsigned(8 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- [P] pixel path
    signal p_x    : unsigned(11 downto 0) := (others => '0');
    signal p_cd   : unsigned(9 downto 0) := (others => '0');            -- NC - 1 .. 0, then -1 .. -NC (right half)
    signal p_ra, p_ra2, p_ra3, p_ra4, p_ra5 : unsigned(8 downto 0) := (others => '0');
    signal p_rgt  : std_logic_vector(1 to 5) := (others => '0');
    signal p_par  : std_logic_vector(1 to 14) := (others => '0');
    signal p_cwe  : std_logic := '0';
    signal p_cwa  : unsigned(8 downto 0) := (others => '0');
    signal p3_q   : std_logic_vector(30 downto 0) := (others => '0');
    signal p_acc, p_vals : std_logic_vector(29 downto 0) := (others => '0');
    signal p4_f, p5_f : std_logic := '0';
    signal p_top  : std_logic := '1';
    type t_u10x3 is array (0 to 2) of unsigned(9 downto 0);
    type t_u8x3 is array (0 to 2) of unsigned(7 downto 0);
    signal p5_h   : std_logic_vector(7 downto 0) := (others => '0');
    signal p5_ta  : t_u8x3 := (others => (others => '0'));
    signal p5_z, p6_z, p7_z : std_logic_vector(2 downto 0) := (others => '0');
    signal t0_a, t1_a : unsigned(7 downto 0) := (others => '0');
    signal t0_q, t1_q : std_logic_vector(9 downto 0) := (others => '0');
    signal tf_r, tf_g : unsigned(9 downto 0) := (others => '0');
    signal p8_t   : t_u10x3 := (others => (others => '0'));
    signal p9_y1, p9_y2, p9_y3 : signed(19 downto 0) := (others => '0');
    signal p9_u1, p9_u2, p9_u3 : signed(19 downto 0) := (others => '0');
    signal p9_v1, p9_v2, p9_v3 : signed(19 downto 0) := (others => '0');
    signal p10_y, p10_u, p10_v : unsigned(9 downto 0) := (others => '0');
    signal p_ink  : std_logic_vector(6 to 10) := (others => '0');

    type t_ls is array (0 to 511) of std_logic_vector(7 downto 0);
    signal ls : t_ls := (others => (others => '0'));
    attribute no_rw_check of ls : signal is true;
    signal ls_ra, ls_wa : unsigned(8 downto 0) := (others => '0');
    signal ls_q, ls_f, ls_wd : std_logic_vector(7 downto 0) := (others => '0');
    signal ls_we : std_logic := '0';

    -- [F] output conditioning
    signal s_y11, s_u11, s_v11 : unsigned(9 downto 0) := to_unsigned(512, 10);
    type t_u10 is array (natural range <>) of unsigned(9 downto 0);
    signal s_d1, s_d2 : t_u10(0 to 2) := (to_unsigned(64, 10), to_unsigned(512, 10), to_unsigned(512, 10));
    signal s_y13, s_y14 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u13, s_u14 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_v13, s_v14 : unsigned(9 downto 0) := to_unsigned(512, 10);

    constant C_INK_Y : unsigned(9 downto 0) := to_unsigned(112, 10);   -- INK RGB (61, 51, 72) through the matrix
    constant C_INK_U : unsigned(9 downto 0) := to_unsigned(515, 10);
    constant C_INK_V : unsigned(9 downto 0) := to_unsigned(520, 10);
    type t_gel is array (0 to 2) of integer range 0 to 15;
    constant C_GEL : t_gel := (1, 2, 5);                               -- the sky's tint (Gel): 1.0, 0.964, 0.930
begin

    ---------------------------------------------------------------------------
    -- memories (one write statement each; registered reads)
    ---------------------------------------------------------------------------
    p_stram : process(clk)
    begin
        if rising_edge(clk) then
            st_q <= st_ram(to_integer(st_ra));
            if ve_stwe = '1' then st_ram(to_integer(ve_stwa)) <= ve_stwd; end if;
        end if;
    end process p_stram;

    p_cb0 : process(clk)
    begin
        if rising_edge(clk) then
            cb0_q <= cb0(to_integer(cb0_ra));
            if cb0_we = '1' then cb0(to_integer(cb0_wa)) <= cb0_wd; end if;
        end if;
    end process p_cb0;

    p_cb1 : process(clk)
    begin
        if rising_edge(clk) then
            cb1_q <= cb1(to_integer(cb1_ra));
            if cb1_we = '1' then cb1(to_integer(cb1_wa)) <= cb1_wd; end if;
        end if;
    end process p_cb1;

    p_camram : process(clk)
    begin
        if rising_edge(clk) then
            c_rq <= cam_ram(to_integer(c_ra));
            if c_we = '1' then cam_ram(to_integer(c_wa)) <= c_wd; end if;
        end if;
    end process p_camram;

    p_lsram : process(clk)
    begin
        if rising_edge(clk) then
            ls_q <= ls(to_integer(ls_ra));
            if ls_we = '1' then ls(to_integer(ls_wa)) <= ls_wd; end if;
        end if;
    end process p_lsram;

    p_exp0 : process(clk)
    begin
        if rising_edge(clk) then
            t0_q <= C_SC_EXP(to_integer(t0_a));
        end if;
    end process p_exp0;
    p_exp1 : process(clk)
    begin
        if rising_edge(clk) then
            t1_q <= C_SC_EXP(to_integer(t1_a));
        end if;
    end process p_exp1;

    ---------------------------------------------------------------------------
    -- [A] TIMING + [B] SWITCHES AND CONTROLS
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_t : integer range 0 to 15;
        variable v_k : unsigned(9 downto 0);
        variable v_p6 : unsigned(12 downto 0);
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            v_t := to_integer(unsigned(s_tid));
            s_cls <= C_SC_TCLASS(v_t);
            if C_SC_TCLASS(v_t) >= 3 then s_sd <= '1'; else s_sd <= '0'; end if;
            if v_t = 3 or v_t = 7 or v_t = 9 or v_t = 11 or v_t = 13 then s_slow <= '1'; else s_slow <= '0'; end if;

            -- vblank zone: no avid for 1024 clocks
            if data_in.avid = '1' then
                s_idle <= (others => '0');
            elsif s_idle /= 1023 then
                s_idle <= s_idle + 1;
            end if;
            if s_idle = 1023 then s_zone <= '1'; else s_zone <= '0'; end if;
            s_zone_d <= s_zone;
            s_zgo <= s_zone and not s_zone_d;
            if s_zone = '0' then
                s_zc <= (others => '0');
            elsif s_zc /= 4095 then
                s_zc <= s_zc + 1;
            end if;

            -- width: source avid pixels per line, max over the field; rows: avid rises since the zone
            s_avq <= data_in.avid;
            s_avr <= data_in.avid and not s_avq;
            if data_in.avid = '1' then
                s_hcnt <= s_hcnt + 1;
            elsif s_avq = '1' then
                if s_hcnt > s_wmax then s_wmax <= s_hcnt; end if;
                s_hcnt <= (others => '0');
            end if;
            if s_zgo = '1' then
                s_row <= (others => '0');
            elsif s_avr = '1' and s_row /= 2047 then
                s_row <= s_row + 1;
            end if;

            if s_zgo = '1' then
                s_w <= s_wmax; s_wmax <= (others => '0');
                s_s7    <= registers_in(6)(0);
                s_s8    <= registers_in(6)(1);
                s_light <= registers_in(6)(2);
                s_lead  <= registers_in(6)(3);
                s_src   <= registers_in(6)(4);
            end if;
            s_nc  <= s_w(11 downto 2);

            -- K1 size: the label index at load (0 .. 3), else four zones (the top two bits) latched 8 counts inside
            -- (the ends at once)
            v_k := unsigned(registers_in(0));
            if v_k < 4 then
                s_sz <= v_k(1 downto 0);
            elsif v_k(7 downto 3) /= "00000" and v_k(7 downto 3) /= "11111" then
                s_sz <= v_k(9 downto 8);
            elsif v_k(9 downto 3) = "0000000" then
                s_sz <= "00";
            elsif v_k(9 downto 3) = "1111111" then
                s_sz <= "11";
            end if;

            -- K4 colour: the label index at load (0 .. 5), else six zones (6 K4 / 1024) latched 8 counts inside
            -- (the ends at once); the engine takes 12 x the set
            v_k := unsigned(registers_in(3));
            v_p6 := shift_left(resize(v_k, 13), 2) + shift_left(resize(v_k, 13), 1);
            if v_k < 6 then
                s_pal <= v_k(2 downto 0);
            elsif v_p6(9 downto 4) > 2 and v_p6(9 downto 4) < 61 then
                s_pal <= v_p6(12 downto 10);
            elsif v_k(9 downto 3) = "0000000" then
                s_pal <= "000";
            elsif v_k(9 downto 3) = "1111111" then
                s_pal <= "101";
            end if;
            s_palo <= shift_left(resize(s_pal, 7), 3) + shift_left(resize(s_pal, 7), 2);

            s_hsync_sr(0) <= data_in.hsync_n; s_vsync_sr(0) <= data_in.vsync_n;
            for i in 1 to C_LAT - 1 loop
                s_hsync_sr(i) <= s_hsync_sr(i - 1); s_vsync_sr(i) <= s_vsync_sr(i - 1);
            end loop;
            av(1 to C_LAT) <= av(0 to C_LAT - 1);
        end if;
    end process p_ctrl;
    av(0) <= g_avid;

    ---------------------------------------------------------------------------
    -- [C] THE VECTOR ENGINE.  Held until the first zone, started (go) at every
    -- zone it is parked at WAIT for; restarted when 8 zones pass without it
    -- reaching WAIT.  IN ports registered here; OUT words latched.
    ---------------------------------------------------------------------------
    u_ve : entity work.schotter_ve
        port map (clk => clk, i_rst => ve_rst, i_go => ve_go, i_lanes => '0', i_light => s_light, i_pal => s_palo,
                  o_pidx => ve_pidx, i_pdata => ve_pdata, o_owe => ve_owe, o_oidx => ve_oidx, o_odata => ve_odata,
                  o_st_we => ve_stwe, o_st_wa => ve_stwa, o_st_wd => ve_stwd,
                  o_gend => ve_gend, o_geo => ve_geo, o_wait => ve_wait, o_dbg => open, o_dbgw => open);

    p_vctl : process(clk)
        variable v_c : integer range 0 to 7;
        variable v_p : unsigned(23 downto 0);
    begin
        if rising_edge(clk) then
            ve_go <= '0';
            ve_rst <= ve_held;
            if ve_wait = '1' then s_wsaw <= '1'; end if;
            if s_zgo = '1' then
                ve_held <= '0';
                if ve_wait = '1' and ve_held = '0' then
                    ve_go <= '1';
                    s_gok <= '0';
                end if;
                if s_wsaw = '1' then
                    s_wdc <= (others => '0');
                elsif s_wdc = 8 then
                    s_wdc <= (others => '0');
                    ve_rst <= '1';
                else
                    s_wdc <= s_wdc + 1;
                end if;
                s_wsaw <= '0';
            end if;
            if ve_gend = '1' then s_gok <= '1'; end if;
            -- OUT 0 .. 2: the camera grid (pitch in px, in lines; the first row's lower edge, the columns, the rows);
            -- OUT 3: the engine's camera pointer
            if ve_owe = '1' then
                case ve_oidx is
                    when "00" => c_ppx <= unsigned(ve_odata(10 downto 0));
                    when "01" => c_ppl <= unsigned(ve_odata(10 downto 0));
                    when "10" => c_r1 <= unsigned(ve_odata(10 downto 0));
                                 c_cols <= unsigned(ve_odata(18 downto 16));
                                 c_rows <= unsigned(ve_odata(22 downto 20));
                                 c_en <= '1';
                    when others => c_cp <= unsigned(ve_odata(5 downto 0));
                end case;
            end if;

            -- IN ports (schotter.py set_ports): the raw knobs, the glide factor, the decoded size, the field-latched
            -- switches, the field period, the class's scales, the camera word at the pointer
            v_c := s_cls;
            v_p := (others => '0');
            case to_integer(ve_pidx) is
                when 0  => v_p(9 downto 0) := unsigned(registers_in(0));
                when 1  => v_p(9 downto 0) := unsigned(registers_in(1));
                when 2  => v_p(9 downto 0) := unsigned(registers_in(2));
                when 3  => if s_slow = '1' then v_p(10) := '1';                  -- 1024
                           else v_p(9) := '1'; end if;                           -- 512
                when 4  => v_p(9 downto 0) := unsigned(registers_in(4));
                when 5  => v_p(9 downto 0) := unsigned(registers_in(5));
                when 6  => v_p(9 downto 0) := unsigned(registers_in(7));
                when 7  => v_p(1 downto 0) := s_sz;
                when 8  => v_p(0) := s_s8;
                when 9  => v_p(0) := s_src;
                when 10 => v_p(15 downto 0) := to_unsigned(C_SC_TF(to_integer(unsigned(s_tid))), 16);
                when 11 => v_p(0) := s_s7;
                when 13 => v_p(10 downto 0) := to_unsigned(C_SC_VXQ(v_c), 11);
                when 14 => v_p(10 downto 0) := to_unsigned(C_SC_VYQ(v_c), 11);
                when 17 => v_p(15 downto 0) := unsigned(c_hold);
                when others => null;
            end case;
            ve_pdata <= std_logic_vector(v_p);
        end if;
    end process p_vctl;

    ---------------------------------------------------------------------------
    -- [S] Camera: the source's luma (Y >> 4) on a grid mirror-symmetric about the
    -- centre (|x| = 16 + 32 n px on lines 8 + 16 n; SD 8 + 16 n px, lines 4 + 8
    -- n), summed with a count into the word pair of the pane whose home cell
    -- holds it: column = how many of k x pitch (k < cols) |x| reaches, row =
    -- how many row edges (r1 + k x pitch, k < rows - 1) the line has passed.
    -- One RAM, two banks by field (the samples in one, the engine reads the
    -- other); a sample is a read-modify-write (2 reads, 2 writes), the engine's
    -- reads take the read port in between; the zone clears the new bank.
    ---------------------------------------------------------------------------
    p_cams : process(clk)
        variable v_d   : unsigned(12 downto 0);
        variable v_ds  : unsigned(11 downto 0);
        variable v_col : unsigned(2 downto 0);
        variable v_sm  : std_logic;
    begin
        if rising_edge(clk) then
            -- the grid's column edges
            c_b1 <= resize(c_ppx, 12);
            c_b2 <= resize(c_ppx & '0', 12);
            c_b3 <= c_b1 + c_b2;
            c_b4 <= resize(c_ppx & "00", 12);
            c_half <= '0' & s_w(11 downto 1);
            if s_zgo = '1' then c_bank <= not c_bank; end if;

            -- the lines: the count, the row (held at the start during the zone), the sample lines. The avid fall
            -- and the row tests are registered a clock ahead (c_line, c_nb and c_row change only at a fall or in
            -- the zone, a line apart)
            c_fall <= s_avq and not data_in.avid;
            if c_line + 1 = c_nb then c_eq <= '1'; else c_eq <= '0'; end if;
            if c_row /= c_rows - 1 then c_nl <= '1'; else c_nl <= '0'; end if;
            if s_zone = '1' then
                c_line <= (others => '0'); c_row <= (others => '0'); c_rb <= (others => '0'); c_nb <= c_r1;
            elsif c_fall = '1' then
                c_line <= c_line + 1;
                if c_eq = '1' and c_nl = '1' then
                    c_row <= c_row + 1;
                    c_rb <= c_rb + resize(c_cols, 5);
                    c_nb <= c_nb + c_ppl;
                end if;
            end if;
            if s_sd = '1' then
                if c_line(2 downto 0) = "100" then c_lok <= '1'; else c_lok <= '0'; end if;
            else
                if c_line(3 downto 0) = "1000" then c_lok <= '1'; else c_lok <= '0'; end if;
            end if;

            -- 1: the pixel and its index
            c_y1 <= unsigned(data_in.y(9 downto 4));
            c_k1 <= s_hcnt;
            c_v1 <= data_in.avid and c_en and c_lok;
            -- 2: |x| from the centre (the left half's one's complement), the sample columns
            v_d := resize(c_k1, 13) - resize(c_half, 13);
            if v_d(12) = '1' then v_ds := not v_d(11 downto 0); else v_ds := v_d(11 downto 0); end if;
            if s_sd = '1' then
                if v_ds(3 downto 0) = "1000" then v_sm := '1'; else v_sm := '0'; end if;
            else
                if v_ds(4 downto 0) = "10000" then v_sm := '1'; else v_sm := '0'; end if;
            end if;
            c_d2 <= v_ds; c_v2 <= c_v1 and v_sm; c_y2 <= c_y1;
            -- 3: the column
            v_col := (others => '0');
            if c_d2 >= c_b1 and c_cols > 1 then v_col := v_col + 1; end if;
            if c_d2 >= c_b2 and c_cols > 2 then v_col := v_col + 1; end if;
            if c_d2 >= c_b3 and c_cols > 3 then v_col := v_col + 1; end if;
            if c_d2 >= c_b4 and c_cols > 4 then v_col := v_col + 1; end if;
            c_col3 <= v_col; c_v3 <= c_v2; c_y3 <= c_y2;

            -- 4 .. : the read-modify-write (s1: read the sum; s2: read the count; s3: sum + Y; s4: count + 1),
            -- the writes a clock behind; otherwise the read port reads the engine's word
            c_s(1) <= c_v3; c_s(2 to 4) <= c_s(1 to 3);
            c_rv <= '0';
            if c_v3 = '1' then
                c_ln <= c_rb + resize(c_col3, 5);
                c_ya <= c_y3;
                c_ra <= c_bank & (c_rb + resize(c_col3, 5)) & '0';
            elsif c_s(1) = '1' then
                c_ra <= c_bank & c_ln & '1';
            else
                c_ra <= (not c_bank) & c_cp;
                c_rv <= '1';
            end if;
            c_rv2 <= c_rv;
            if c_rv2 = '1' then c_hold <= c_rq; end if;
            if c_s(2) = '1' then c_sum <= unsigned(c_rq) + resize(c_ya, 16); end if;
            if c_s(3) = '1' then c_cnt <= unsigned(c_rq) + 1; end if;
            c_we <= '0';
            if s_zone = '1' and s_zc(11 downto 6) = "000001" then
                c_we <= '1'; c_wa <= c_bank & s_zc(5 downto 0); c_wd <= (others => '0');
            elsif c_s(3) = '1' then
                c_we <= '1'; c_wa <= c_bank & c_ln & '0'; c_wd <= std_logic_vector(c_sum);
            elsif c_s(4) = '1' then
                c_we <= '1'; c_wa <= c_bank & c_ln & '1'; c_wd <= std_logic_vector(c_cnt);
            end if;
        end if;
    end process p_cams;

    ---------------------------------------------------------------------------
    -- [A] Generated avid (parity-locked: it starts 6 clocks after the source's
    -- first avid sample, 7 on a line whose hsync parity differs; field-latched
    -- width).  The output avid is this one + C_AV = the source avid + C_LAT.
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
            g_rsr <= g_rsr(3 downto 0) & '0';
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
    g_start <= '1' when (g_sel = '0' and g_rsr(3) = '1') or (g_sel = '1' and g_rsr(4) = '1') else '0';

    ---------------------------------------------------------------------------
    -- [E] LINE ENGINE.  Kicked at every source avid rise (the next row; the
    -- banks swap) and, for row 0, in the vblank once the shape table is whole.
    -- One window of four 4-clock slots per lane (lane 31 first, then 0 .. 30).
    -- Every slot reads its own operands at fixed phases: P0 (phase 0), the
    -- geometry word {f, hw} (1), P1 (2), the film word W (3); a read asked at
    -- clock c lands in st_qr at c + 3 (ev0 .. ev3).  The slots are Bouquet's Fan
    -- slots 4 .. 7 (its numbering kept): the pane's sides E-E', E-B, B-B' and
    -- E'-B' (slot 7, Bouquet's diagonal E-B', with its P0 moved to E').
    ---------------------------------------------------------------------------
    p_seq : process(clk)
        variable v_s   : unsigned(3 downto 0);
        variable v_sw  : unsigned(2 downto 0);
        variable v_ph  : unsigned(1 downto 0);
        variable v_w   : unsigned(3 downto 0);
        variable v_iv  : std_logic;
        variable v_pin : std_logic;
        variable v_kick : std_logic;
        variable v_row : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            -- kicks
            v_kick := '0';
            v_row := (others => '0');
            le_kick <= '0';
            if s_zone = '1' and s_avr = '0' then                -- (the zone yields to the first line's avid rise)
                if s_zgo = '1' then le_r0 <= '0'; le_run <= '0'; end if;
                if s_gok = '1' and le_r0 = '0' and z_swe = '0' and s_zc > 600 then
                    v_kick := '1'; le_r0 <= '1';
                end if;
            elsif s_avr = '1' then
                e_lpar <= not e_lpar;
                if s_row = 0 then p_top <= '1'; else p_top <= '0'; end if;
                v_row := s_row + 1;
                if s_gok = '1' then v_kick := '1'; end if;
            end if;
            if v_kick = '1' then
                le_run <= '1'; le_kick <= '1';
                le_k <= (others => '1'); le_c <= (others => '0');
                le_y4 <= signed(resize(v_row & "10", 16));
            elsif le_run = '1' then
                if le_k = 30 and le_c = C_LW then
                    le_run <= '0';
                elsif le_c = C_LW then
                    le_c <= (others => '0');
                    le_k <= le_k + 1;
                else
                    le_c <= le_c + 1;
                end if;
            end if;

            -- this clock's read (ST word) and slot issue; the window's slot 0 .. 3 is Bouquet's Fan slot 4 .. 7
            v_sw := '0' & le_c(3 downto 2);
            v_s := resize(v_sw, 4) + 4;
            v_ph := le_c(1 downto 0);
            v_pin := '0';                                              -- (no spine)
            case v_ph is
                when "00" =>                                           -- P0: E, B for B-B', E' for E'-B'
                    if v_s = 2 or v_s = 6 then v_w := x"1";
                    elsif v_s = 7 then v_w := x"2";
                    else v_w := x"0"; end if;
                when "01" =>                                           -- {f, hw}
                    case to_integer(v_s) is
                        when 1 | 5  => v_w := x"5";
                        when 4 | 6  => v_w := x"D";
                        when others => v_w := x"E";
                    end case;
                when "10" =>                                           -- P1
                    case to_integer(v_s) is
                        when 1 | 2 | 5 => v_w := x"1";
                        when 4         => v_w := x"2";
                        when others    => v_w := x"3";
                    end case;
                when others =>                                         -- W
                    case to_integer(v_s) is
                        when 1      => v_w := x"6";
                        when 2      => v_w := x"7";
                        when others => v_w := v_s + 5;
                    end case;
            end case;
            st_ra <= le_k(4 downto 0) & v_w;
            v_iv := '0';
            if le_run = '1' and v_ph = 0 then
                if v_pin = '1' then
                    if v_sw = 0 then v_iv := '1'; end if;
                elsif v_sw < C_NS then
                    v_iv := '1';
                end if;
            end if;
            it_v(1) <= v_iv; it_s(1) <= v_s; it_p(1) <= v_pin;
            for i in 2 to 3 loop
                it_v(i) <= it_v(i - 1); it_s(i) <= it_s(i - 1); it_p(i) <= it_p(i - 1);
            end loop;
            st_qr <= st_q;
        end if;
    end process p_seq;

    ---------------------------------------------------------------------------
    -- [E] the evaluator (a slot every 4 clocks; a stage register holds 4 clocks)
    --   ev0  P0: x0, d0 = Y - y0; the mode, the nib     ev1  {f, hw}; dm = |d0| (disc) or d0, clamped; 3 dm
    --   ev2 .. ev5  dy x m, a radix-8 Booth digit a clock, top first (ev2 P1: x1, d1; ev3 W, x0 < x1, the row test;
    --               ev4 G, H and the nib box L, R)
    --   ev6  >> (14 - e), clamped     ev7  the sides     ev8  clipped     ev9  the span's test
    --   ev10 deposits (the second at ev12)
    ---------------------------------------------------------------------------
    p_eval : process(clk)
        variable v_si2  : integer range 0 to 15;
        variable v_md   : unsigned(2 downto 0);
        variable v_md2  : unsigned(2 downto 0);
        variable v_p    : std_logic_vector(31 downto 0);
        variable v_piv  : std_logic_vector(31 downto 0);
        variable v_f    : std_logic_vector(15 downto 0);
        variable v_hw   : unsigned(15 downto 0);
        variable v_ad   : signed(17 downto 0);
        variable v_ry18 : signed(17 downto 0);
        variable v_t0, v_t1, v_t2, v_t3 : signed(17 downto 0);
        variable v_dm   : signed(14 downto 0);
        variable v_s15  : unsigned(15 downto 0);
        variable v_g    : std_logic_vector(3 downto 0);
        variable v_t    : std_logic_vector(2 downto 0);
        variable v_neg  : std_logic;
        variable v_pm   : signed(17 downto 0);
        variable v_a    : signed(26 downto 0);
        variable v_sh   : unsigned(3 downto 0);
        variable v_shf  : signed(26 downto 0);
        variable v_mn, v_mx : signed(17 downto 0);
        variable v_ok, v_e1, v_e2, v_n1, v_n2 : std_logic;
        variable v_x1d, v_x2d : signed(17 downto 0);
        variable v_p1   : std_logic_vector(31 downto 0);
    begin
        if rising_edge(clk) then
            ev(1) <= ev0;
            ev(2 to 12) <= ev(1 to 11);
            v_piv := std_logic_vector(to_signed(C_SC_PY4(s_cls), 16)) & x"0000";     -- x from the centre

            ------------------------------------------------ the mode and the P0 source, a clock ahead of ev0
            -- (from the iterator's stage 2, which is stage 3 at ev0)
            v_si2 := to_integer(it_s(2));
            if it_p(2) = '1' then v_md2 := M_PIN;
            elsif v_si2 < 2 then v_md2 := M_SEG;
            elsif v_si2 = 2 then v_md2 := M_DISC;
            else v_md2 := M_EDGE; end if;
            e0_md <= v_md2;
            if it_p(2) = '1' then e0_ps <= "00";                                  -- the spine's y (fabric)
            else e0_ps <= "10"; end if;                                             -- the shape table

            ------------------------------------------------ ev0: P0, the mode, the nib
            v_md := e0_md;
            -- P0 at ev0, P1 at ev2
            if e0_ps = "00" then v_p := v_piv;
            else v_p := st_qr; end if;
            if r_md = M_PIN then v_p1 := v_piv;
            else v_p1 := st_qr; end if;
            if ev(2) = '1' then
                r_x1 <= signed(v_p1(15 downto 0));
                r_d1 <= resize(le_y4, 17) - resize(signed(v_p1(31 downto 16)), 17);
            end if;
            if ev0 = '1' then
                r_x0 <= signed(v_p(15 downto 0));
                r_d0 <= resize(le_y4, 17) - resize(signed(v_p(31 downto 16)), 17);
                r_md <= v_md; r_s <= it_s(3);
                if v_md = M_PIN then
                    r_rx <= to_unsigned(C_SC_SPX(s_cls), 8); r_ry <= to_unsigned(C_SC_SPY(s_cls), 8);
                elsif v_md = M_DISC then
                    r_rx <= to_unsigned(C_SC_FBX(s_cls), 8); r_ry <= to_unsigned(C_SC_FBY(s_cls), 8);
                elsif v_md = M_EDGE then
                    r_rx <= (others => '0'); r_ry <= (others => '0');
                else
                    r_rx <= to_unsigned(C_SC_FRX(s_cls), 8); r_ry <= to_unsigned(C_SC_FRY(s_cls), 8);
                end if;
            end if;

            ------------------------------------------------ ev1: {f, hw}; dm
            v_f := st_qr(31 downto 16);
            v_hw := unsigned(st_qr(15 downto 0));
            if r_md = M_DISC or r_md = M_PIN then
                v_f := x"A" & std_logic_vector(to_unsigned(C_SC_K16(s_cls), 12));
                v_hw := to_unsigned(C_SC_ABD(s_cls), 16);
            elsif r_md = M_EDGE then
                if r_s = 6 then v_f := st_qr(15 downto 0); end if;
                v_hw := (others => '0');
            end if;
            if (r_md = M_DISC or r_md = M_PIN) and r_d0(16) = '1' then
                v_ad := resize(not r_d0, 18);
            else
                v_ad := resize(r_d0, 18);
            end if;
            v_dm := f_clamp15(v_ad);
            -- 3 dm as dm + 2 dm over the low 15 bits only (no sign bit on both inputs of one carry), then the top two
            v_s15 := ('0' & unsigned(v_dm)) + ('0' & unsigned(v_dm(13 downto 0)) & '0');
            if ev(1) = '1' then
                r_fe <= unsigned(v_f(15 downto 12)); r_hw <= v_hw;
                r_dm <= v_dm;
                r_dm3 <= signed(v_dm(14) & std_logic_vector(v_s15));
            end if;
            if ev(1) = '1' then r_fs <= v_f(11 downto 0) & '0';
            else r_fs <= r_fs(9 downto 0) & "000"; end if;

            ------------------------------------------------ ev2 .. ev5: dy x m, radix-8 Booth digits, top first
            -- digit = -4 b2 + 2 b1 + b0 + (the bit below), -4 .. 4: a selected multiple of dm, one's complement when
            -- negative with the +1 in the shifted accumulator's empty bit 0, so one adder a clock
            v_g := r_fs(12 downto 9);
            v_neg := v_g(3);
            if v_g(3) = '1' then v_t := not v_g(2 downto 0); else v_t := v_g(2 downto 0); end if;
            v_pm := (others => '0');
            if v_t = "001" or v_t = "010" then v_pm := v_pm or resize(r_dm, 18); end if;
            if v_t = "011" or v_t = "100" then v_pm := v_pm or shift_left(resize(r_dm, 18), 1); end if;
            if v_t = "101" or v_t = "110" then v_pm := v_pm or resize(r_dm3, 18); end if;
            if v_t = "111" then v_pm := v_pm or shift_left(resize(r_dm, 18), 2); end if;
            if v_neg = '1' then v_pm := not v_pm; end if;
            if ev(2) = '1' then v_a := (others => '0'); else v_a := shift_left(r_acc, 3); end if;
            v_a(0) := v_neg;
            if ev(2) = '1' or ev(3) = '1' or ev(4) = '1' or ev(5) = '1' then
                r_acc <= v_a + resize(v_pm, 27);
            end if;
            if ev(5) = '1' then r_e <= r_fe; end if;

            ------------------------------------------------ ev3: W; x0 < x1; the row test
            if ev(3) = '1' then
                r_w <= st_qr(23 downto 0);
                if r_x0 < r_x1 then r_cx <= '1'; else r_cx <= '0'; end if;
                v_ry18 := signed(resize(r_ry, 18));
                v_t0 := resize(r_d0, 18) + v_ry18;
                v_t1 := resize(r_d1, 18) + v_ry18;
                v_t2 := resize(r_d0, 18) - v_ry18;
                v_t3 := resize(r_d1, 18) - v_ry18;
                r_vy <= (not v_t0(17) or not v_t1(17)) and (v_t2(17) or v_t3(17));
                if r_d0 > r_d1 then r_c <= '1'; else r_c <= '0'; end if;
            end if;

            ------------------------------------------------ ev4: G, H (the centre's half-width offsets); L, R
            if ev(4) = '1' then
                r_g <= resize(r_x0, 18) - signed(resize(r_hw, 18));
                r_h <= resize(r_x0, 18) + signed(resize(r_hw, 18));
                if r_cx = '1' then v_mn := resize(r_x0, 18); v_mx := resize(r_x1, 18);
                else v_mn := resize(r_x1, 18); v_mx := resize(r_x0, 18); end if;
                r_l <= v_mn - signed(resize(r_rx, 18));
                r_r <= v_mx + signed(resize(r_rx, 18));
                r4_md <= r_md;
            end if;

            ------------------------------------------------ ev6: >> (14 - e), clamped
            v_sh := to_unsigned(14, 4) - r_e;
            v_shf := shift_right(r_acc, to_integer(v_sh));
            if ev(6) = '1' then
                if v_shf(26) = '0' and v_shf(25 downto 14) /= "000000000000" then r_ps <= to_signed(16383, 16);
                elsif v_shf(26) = '1' and v_shf(25 downto 14) /= "111111111111" then r_ps <= to_signed(-16384, 16);
                else r_ps <= v_shf(15 downto 0); end if;
            end if;

            ------------------------------------------------ ev7: the span's sides (a disc: A - |dy| K)
            if ev(7) = '1' then
                r_al <= r_g + resize(r_ps, 18);
                if r4_md = M_DISC or r4_md = M_PIN then r_ar <= r_h - resize(r_ps, 18);
                else r_ar <= r_h + resize(r_ps, 18); end if;
                r7_vy <= r_vy; r7_c <= r_c; r7_w <= r_w;
            end if;

            ------------------------------------------------ ev8: clipped to the nib box
            if ev(8) = '1' then
                if r4_md = M_EDGE or r_al > r_l then r_xl <= r_al; else r_xl <= r_l; end if;
                if r_ar < r_r then r_xr <= r_ar; else r_xr <= r_r; end if;
                r8_md <= r4_md;
            end if;

            ------------------------------------------------ ev9: the span's test
            if ev(9) = '1' then
                if r_xl < r_xr then r9_ok <= r7_vy; else r9_ok <= '0'; end if;
            end if;

            ------------------------------------------------ ev10: deposits (two at most: now and two clocks on)
            v_e1 := '0'; v_e2 := '0'; v_n1 := '0'; v_n2 := '1';
            v_x1d := r_xl; v_x2d := r_xr;
            v_ok := r9_ok;
            if ev(10) = '1' then
                case r8_md is
                    when M_SEG | M_DISC =>
                        v_e1 := v_ok; v_e2 := v_ok;
                    when M_PIN =>                                  -- the spine: a band on its rows, closed
                        v_e2 := r7_vy;                             -- past the right edge (the clamp)
                        v_x2d := (17 => '0', others => '1');
                    when M_EDGE =>
                        v_e1 := r7_vy; v_n1 := r7_c;
                    when others => null;
                end case;
                pd_v <= v_e2; pd_x <= v_x2d; pd_neg <= v_n2;
            end if;

            -- the deposit register: the first deposit at ev10, the second at ev12 (the same W)
            dq_ld <= '0';
            if ev(10) = '1' then
                dq_v <= v_e1; dq_x <= v_x1d; dq_neg <= v_n1; dq_ld <= '1';
                dq_w <= r7_w;
            elsif ev(12) = '1' then
                dq_v <= pd_v; dq_x <= pd_x; dq_neg <= pd_neg; dq_ld <= '1';
            end if;
        end if;
    end process p_eval;
    ev0 <= it_v(3);

    ---------------------------------------------------------------------------
    -- [D] deposits: |x| (x is from the centre; a left-half deposit folds over
    -- as its one's complement, its sign flips), the cell and 1/4-cell
    -- position, the film word's three channels;
    -- part = (e f + 2) >> 2 into the next cell, the rest into the cell; a
    -- deposit at or past the half's last cell lands whole in that cell (the
    -- films and the spine that run off the right edge close there).  Then the
    -- read-modify-write.
    ---------------------------------------------------------------------------
    p_dep : process(clk)
        variable v_au  : unsigned(17 downto 0);
        variable v_e   : signed(7 downto 0);
        variable v_p   : signed(9 downto 0);
        variable v_w1  : signed(7 downto 0);
        variable v_w0  : signed(7 downto 0);
        variable v_d0, v_d1 : std_logic_vector(29 downto 0);
        variable v_cell : unsigned(9 downto 0);
        variable v_dd  : std_logic_vector(29 downto 0);
        variable v_ok  : std_logic;
        variable v_sel : std_logic_vector(30 downto 0);
    begin
        if rising_edge(clk) then
            dp(2) <= dq_ld; dp(3 to 5) <= dp(2 to 4);
            -- P1
            if dq_ld = '1' then
                if dq_x(17) = '1' then
                    v_au := unsigned(not dq_x); p1_ng <= not dq_neg;                  -- |u| - 1
                else
                    v_au := unsigned(dq_x); p1_ng <= dq_neg;
                end if;
                if v_au(17 downto 13) /= "00000" then p1_c <= (others => '1');
                else p1_c <= v_au(12 downto 3); end if;
                p1_f <= v_au(2 downto 1);
                if v_au(2 downto 1) /= "00" then p1_fn <= '1'; else p1_fn <= '0'; end if;
                p1_e(7 downto 0) <= dq_w(7 downto 0);
                p1_e(15 downto 8) <= std_logic_vector(unsigned(dq_w(15 downto 8)) + ("0000000" & dq_w(7)));
                p1_e(23 downto 16) <= std_logic_vector(unsigned(dq_w(23 downto 16)) + ("0000000" & dq_w(15)));
                if dq_w = x"000000" then p1_v <= '0'; else p1_v <= dq_v; end if;
            end if;
            -- P2: the part for the next cell; at or past the last cell: all of it in the last cell
            if dp(2) = '1' then
                for ch in 0 to 2 loop
                    v_e := signed(p1_e(8 * ch + 7 downto 8 * ch));
                    v_p := to_signed(2, 10);
                    if p1_f(0) = '1' then v_p := v_p + resize(v_e, 10); end if;
                    if p1_f(1) = '1' then v_p := v_p + shift_left(resize(v_e, 10), 1); end if;
                    p2_w1(8 * ch + 7 downto 8 * ch) <= std_logic_vector(v_p(9 downto 2));
                end loop;
                if p1_c >= s_nc1 then
                    p2_c <= s_nc1; p2_w1 <= (others => '0');
                else
                    p2_c <= p1_c;
                end if;
                p2_e <= p1_e; p2_ng <= p1_ng; p2_v <= p1_v; p2_fn <= p1_fn;
            end if;
            -- P3: the two cells' words (inverted for a subtraction; the carry-in is the sign)
            if dp(3) = '1' then
                for ch in 0 to 2 loop
                    v_w1 := signed(p2_w1(8 * ch + 7 downto 8 * ch));
                    v_w0 := signed(p2_e(8 * ch + 7 downto 8 * ch)) - v_w1;
                    p3_d0(10 * ch + 9 downto 10 * ch) <= std_logic_vector(resize(v_w0, 10)) xor (9 downto 0 => p2_ng);
                    p3_d1(10 * ch + 9 downto 10 * ch) <= std_logic_vector(resize(v_w1, 10)) xor (9 downto 0 => p2_ng);
                end loop;
                p3_c <= p2_c(8 downto 0);
                if p2_c < s_nc then p3_ok0 <= '1'; else p3_ok0 <= '0'; end if;
                if p2_c < s_nc1 then p3_ok1 <= '1'; else p3_ok1 <= '0'; end if;
                p3_ng <= p2_ng; p3_v <= p2_v; p3_fn <= p2_fn;
            end if;
            -- cell writes: the cell (dp 4), the next (dp 5; not past the half)
            s_nc1 <= s_nc - 1;
            u1_v <= '0';
            if dp(4) = '1' then
                v_dd := p3_d0; v_ok := p3_ok0; v_cell := resize(p3_c, 10);
            else
                v_dd := p3_d1; v_ok := p3_ok1; v_cell := resize(p3_c, 10) + 1;
            end if;
            if (dp(4) = '1' or dp(5) = '1') and p3_v = '1' and v_ok = '1' then
                u1_v <= '1';
            end if;
            u1_a <= v_cell(8 downto 0); u1_d <= v_dd; u1_s <= p3_ng;
            if dp(4) = '1' then u1_fl <= '1'; else u1_fl <= p3_fn; end if;

            -- read-modify-write: 1 address, 2 EBR data, 3 fabric + sum (forwarded from the three before), 4 write
            u2_v <= u1_v; u2_a <= u1_a; u2_d <= u1_d; u2_s <= u1_s; u2_fl <= u1_fl;
            u3_v <= u2_v; u3_a <= u2_a; u3_d <= u2_d; u3_s <= u2_s; u3_fl <= u2_fl;
            if e_lpar = '0' then u_qf <= cb0_q; else u_qf <= cb1_q; end if;
            u4_v <= u3_v; u4_a <= u3_a; u5_v <= u4_v; u5_a <= u4_a;
            if u2_v = '1' and u3_v = '1' and u2_a = u3_a then u_m1 <= '1'; else u_m1 <= '0'; end if;
            if u2_v = '1' and u4_v = '1' and u2_a = u4_a then u_m2 <= '1'; else u_m2 <= '0'; end if;
            if u2_v = '1' and u5_v = '1' and u2_a = u5_a then u_m3 <= '1'; else u_m3 <= '0'; end if;
            if u_m1 = '1' then v_sel := u_wd;
            elsif u_m2 = '1' then v_sel := u_wd2;
            elsif u_m3 = '1' then v_sel := u_wd3;
            else v_sel := u_qf; end if;
            u_we <= u3_v;
            u_wd2 <= u_wd; u_wd3 <= u_wd2;
            if u3_v = '1' then
                u_wa <= u3_a;
                u_wd <= (v_sel(30) or u3_fl) & f_adds30(v_sel(29 downto 0), u3_d, u3_s);
            end if;
        end if;
    end process p_dep;

    -- cell buffer ports: the line engine's bank (e_lpar) gets the read-modify-write, the other the pixel side's
    -- read and clear; the zone sweep clears both
    p_sweep : process(clk)
    begin
        if rising_edge(clk) then
            if s_zone = '1' and s_zc >= 8 and s_zc < 520 then z_swe <= '1'; else z_swe <= '0'; end if;
            z_swa <= resize(s_zc - 8, 9);
        end if;
    end process p_sweep;

    cb0_ra <= u1_a when e_lpar = '0' else p_ra;
    cb1_ra <= u1_a when e_lpar = '1' else p_ra;
    cb0_wa <= z_swa when z_swe = '1' else u_wa when e_lpar = '0' else p_cwa;
    cb1_wa <= z_swa when z_swe = '1' else u_wa when e_lpar = '1' else p_cwa;
    cb0_wd <= (others => '0') when z_swe = '1' or e_lpar = '1' else u_wd;
    cb1_wd <= (others => '0') when z_swe = '1' or e_lpar = '0' else u_wd;
    cb0_we <= '1' when z_swe = '1' else u_we when e_lpar = '0' else p_cwe;
    cb1_we <= '1' when z_swe = '1' else u_we when e_lpar = '1' else p_cwe;

    ---------------------------------------------------------------------------
    -- [P] PIXEL PATH (stage k = av(k)): 0 column; 1 cell address (left half
    -- backward, right half forward); 2 EBR; 3 fabric (right half: the cell is
    -- cleared); 4 the cell's sum; 5 wrap -> 0, + the sky (Gel), table index,
    -- hash, keyer; 6 table (two copies: R G, then B); 7 / 8 the cell's T;
    -- 9 / 10 matrix (Light inverts on the way in); 11 ink, film or black
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_sum : std_logic_vector(29 downto 0);
        variable v_q   : std_logic_vector(29 downto 0);
        variable v_ch  : unsigned(9 downto 0);
        variable v_d   : unsigned(9 downto 0);
        variable v_tn  : t_u10x3;
        variable v_c   : t_u10x3;
        variable v_r, v_g, v_bb : signed(19 downto 0);
        variable v_y, v_u, v_v : signed(19 downto 0);
        variable v_h   : std_logic_vector(3 downto 0);
    begin
        if rising_edge(clk) then
            -- 0 -> 1: the column and the cell (a down-counter: NC - 1 .. 0 on the left half, then -1 .. -NC whose
            -- one's complement is the right half's 0 .. NC - 1)
            if g_start = '1' then
                p_x <= (others => '0');
                p_cd <= s_nc1;
            elsif g_avid = '1' then
                p_x <= p_x + 1;
                if p_x(0) = '1' then p_cd <= p_cd - 1; end if;
            end if;
            if p_cd(9) = '1' then p_ra <= not p_cd(8 downto 0); else p_ra <= p_cd(8 downto 0); end if;
            p_ra2 <= p_ra; p_ra3 <= p_ra2; p_ra4 <= p_ra3; p_ra5 <= p_ra4;
            p_rgt(1) <= p_cd(9); p_rgt(2 to 5) <= p_rgt(1 to 4);
            p_par(1) <= p_x(0);
            for k in 2 to 14 loop p_par(k) <= p_par(k - 1); end loop;
            if e_lpar = '0' then p3_q <= cb1_q; else p3_q <= cb0_q; end if;
            -- the clear (right half, the cell's first pixel, stage 3)
            p_cwe <= av(2) and not p_par(2) and p_rgt(2);
            p_cwa <= p_ra2;

            -- 3 -> 4: the sum (left half: before this cell, then minus it; right half: plus it)
            v_q := p3_q(29 downto 0);
            if p_rgt(3) = '0' then v_q := not v_q; end if;
            v_sum := f_adds30(p_acc, v_q, not p_rgt(3));
            if g_start = '1' then
                p_acc <= (others => '0');
            elsif av(3) = '1' and p_par(3) = '0' then
                p_acc <= v_sum;
                if p_rgt(3) = '0' then p_vals <= p_acc; else p_vals <= v_sum; end if;
                p4_f <= p3_q(30);
            end if;

            -- 4 -> 5: wrapped negatives (>= 960) to 0, + the sky (Gel), the table index (d / 2) and the black
            -- flag (d >= 512); the hash; the row above's hash (keyer store)
            for ch in 0 to 2 loop
                v_ch := unsigned(p_vals(10 * ch + 9 downto 10 * ch));
                if v_ch >= 960 then v_ch := (others => '0'); end if;
                if s_light = '0' then v_ch := v_ch + to_unsigned(C_GEL(ch), 10); end if;
                p5_ta(ch) <= v_ch(8 downto 1);
                p5_z(ch) <= v_ch(9);
            end loop;
            p6_z <= p5_z; p7_z <= p6_z;
            -- the film hash: R xor rotl(G, 3) xor rotl(B, 6) over the sums' low bytes
            p5_h <= p_vals(7 downto 0) xor (p_vals(14 downto 10) & p_vals(17 downto 15))
                    xor (p_vals(21 downto 20) & p_vals(27 downto 22));
            p5_f <= p4_f;
            ls_ra <= p_ra2;                -- the half-cell (the hash line is the mirror's too)
            ls_f <= ls_q;
            -- 5 -> 6: the keyline
            if p_top = '0' and p5_h /= ls_f then v_h := x"1"; else v_h := x"0"; end if;
            p_ink(6) <= (p5_f or v_h(0)) and av(5);
            for k in 7 to 10 loop p_ink(k) <= p_ink(k - 1); end loop;
            ls_we <= av(5) and not p_par(5) and p_rgt(5);   -- the right half writes (the left only reads)
            ls_wa <= p_ra5;
            ls_wd <= p5_h;
            -- 6 -> 7: R and G of the cell (its first pixel); 7 -> 8: the cell's T (B straight from the table)
            if p_par(6) = '0' then tf_r <= unsigned(t0_q); tf_g <= unsigned(t1_q); end if;
            v_tn(0) := tf_r; v_tn(1) := tf_g; v_tn(2) := unsigned(t0_q);
            for ch in 0 to 2 loop
                if p7_z(ch) = '1' then v_tn(ch) := (others => '0'); end if;
            end loop;
            if p_par(7) = '0' then p8_t <= v_tn; end if;
            -- 8 -> 9: Light: 1023 - T; matrix partial products (Y x 256 from 10-bit RGB; U, V x 64 from the top
            -- 8 bits; U = Cr, V = Cb; two-term coefficients: Y 64 128 24, Cr 112 -96 -16, Cb -32 -80 112);
            -- 9 -> 10: sums
            for ch in 0 to 2 loop
                v_c(ch) := p8_t(ch) xor (9 downto 0 => s_light);
            end loop;
            v_r := signed(resize(v_c(0), 20)); v_g := signed(resize(v_c(1), 20)); v_bb := signed(resize(v_c(2), 20));
            p9_y1 <= shift_left(v_r, 6);                                          -- 64 R
            p9_y2 <= shift_left(v_g, 7) + 16384;                                  -- 128 G + 64 x 256
            p9_y3 <= shift_left(v_bb, 4) + shift_left(v_bb, 3);                   -- 24 B
            v_r := signed(resize(v_c(0)(9 downto 2), 20)); v_g := signed(resize(v_c(1)(9 downto 2), 20));
            v_bb := signed(resize(v_c(2)(9 downto 2), 20));
            p9_u1 <= shift_left(v_r, 7) - shift_left(v_r, 4) + 32768;            -- 112 R + 512 x 64
            p9_u2 <= shift_left(v_g, 6) + shift_left(v_g, 5);                     -- 96 G
            p9_u3 <= shift_left(v_bb, 4);                                         -- 16 B
            p9_v1 <= shift_left(v_r, 5);                                          -- 32 R
            p9_v2 <= shift_left(v_g, 6) + shift_left(v_g, 4);                     -- 80 G
            p9_v3 <= shift_left(v_bb, 7) - shift_left(v_bb, 4) + 32768;          -- 112 B + 512 x 64
            v_y := p9_y1 + p9_y2 + p9_y3;
            v_u := p9_u1 - p9_u2 - p9_u3;
            v_v := p9_v3 - p9_v1 - p9_v2;
            p10_y <= unsigned(v_y(17 downto 8));
            p10_u <= unsigned(v_u(15 downto 6));
            p10_v <= unsigned(v_v(15 downto 6));
            -- 10 -> 11: ink or film; black outside the generated avid
            if av(10) = '0' then
                s_y11 <= to_unsigned(64, 10); s_u11 <= to_unsigned(512, 10); s_v11 <= to_unsigned(512, 10);
            elsif s_lead = '1' and p_ink(10) = '1' then
                s_y11 <= C_INK_Y; s_u11 <= C_INK_U; s_v11 <= C_INK_V;
            else
                s_y11 <= p10_y; s_u11 <= p10_u; s_v11 <= p10_v;
            end if;
        end if;
    end process p_pix;
    -- table addresses: the cell's first pixel R and G, its second B (stage 5)
    t0_a <= p5_ta(0) when p_par(5) = '0' else p5_ta(2);
    t1_a <= p5_ta(1);

    ---------------------------------------------------------------------------
    -- [F] Output conditioning (damier's, HW-confirmed against the HD HDMI bars):
    -- [1 2 1]/4 on Y, U and V (neutral outside the row: s_*11 is), luma 13/16
    -- above black, the blanking gate.  13 filter, 14 luma scale and gate = out.
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_s : unsigned(11 downto 0);
        variable v_dl : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            s_d1(0) <= s_y11; s_d1(1) <= s_u11; s_d1(2) <= s_v11;
            s_d2 <= s_d1;
            v_s := resize(s_y11, 12) + shift_left(resize(s_d1(0), 12), 1) + resize(s_d2(0), 12);
            s_y13 <= v_s(11 downto 2);
            v_s := resize(s_u11, 12) + shift_left(resize(s_d1(1), 12), 1) + resize(s_d2(1), 12);
            s_u13 <= v_s(11 downto 2);
            v_s := resize(s_v11, 12) + shift_left(resize(s_d1(2), 12), 1) + resize(s_d2(2), 12);
            s_v13 <= v_s(11 downto 2);
            if s_y13 > 64 then v_dl := s_y13 - 64; else v_dl := (others => '0'); end if;
            if av(C_AV - 1) = '1' then
                s_y14 <= s_y13 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
                s_u14 <= s_u13; s_v14 <= s_v13;
            else
                s_y14 <= to_unsigned(64, 10); s_u14 <= to_unsigned(512, 10); s_v14 <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s_y14);
    data_out.u       <= std_logic_vector(s_u14);
    data_out.v       <= std_logic_vector(s_v14);
    data_out.hsync_n <= s_hsync_sr(C_LAT - 1);
    data_out.vsync_n <= s_vsync_sr(C_LAT - 1);
    data_out.field_n <= data_in.field_n;          -- (tied high on every input; it only changes in the vblank)
    data_out.avid    <= av(C_AV);

end architecture schotter;
