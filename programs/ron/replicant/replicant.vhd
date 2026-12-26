-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Replicant
-- Author:              czartroniks
--
-- The picture rewired as a circuit. Every pixel takes its trace from the line above, k pixels to the left or right,
-- where k follows the scene's contour (a slow 80 x 45 plan of its light): traces gather and run along outlines at clean
-- angles and open into flat plates where nothing happens. A trace carries a number, the distance it has run and the
-- picture's colour, which leaks in a little on every line. New traces start in columns one pitch wide at staggered
-- heights, each with a round via, and light runs down the narrow ones.
--
--   p_tid .. p_srv, p_mu   timing class, generated avid, input, Osc, level, serial multiplier (shared with the round 24 set)
--   p_ctl     once a field: controls, pitch, run, follow, leak, pulse clock
--   p_plan    the plan: cells of light, eased and held; for the next line a value and a row difference a column
--   p_walk    T = N x the slope down, stepped a pixel at a time; ty = the slope across + Follow
--   p_div     k = round(T / ty), 0 .. 9
--   p_col     the start columns: pitch counter from the middle out, staggered heights, trace numbers, vias
--   p_adr     x - k, held to the line, as an address in the stores
--   p_trc     the trace store: number (7) and run (9). Its base moves back 16 words a line, so what a line writes
--             never lands on what it still has to read
--   p_ink     the colour store, two pixels a word (8, 6, 6): the leak, with a rounding that is the same for a whole line
--   p_lit     grooves, lit edges, plate tone, light at a trace's upper end
--   p_pul     light running down the narrow traces
--   p_mix     colour sets, sum, invert
--   p_out     light to luma (white 767), [1 2 1] on Y, U and V, blanking gate, U / V swapped back
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it. s_av(N) = that stage holds a pixel.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture replicant of program_top is

    constant C_E   : natural := 32;            -- the engine's last stage
    constant C_LAT : natural := C_E + 4;       -- data_in -> data_out, must be a multiple of 4 (TOML: processing_delay_clks)
    constant C_SAT : natural := 54;            -- colour gain in 1/32 (54 = 1.7)
    constant C_GY  : natural := 45;            -- plan rows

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

    -- 40 x 2^(-r / 16): the light at a trace's upper end
    function f_fall(r : unsigned(3 downto 0)) return unsigned is
        type t_f is array (0 to 15) of natural range 0 to 63;
        constant c : t_f := (40, 38, 37, 35, 34, 32, 31, 30, 28, 27, 26, 25, 24, 23, 22, 21);
    begin
        return to_unsigned(c(to_integer(r)), 6);
    end function;

    -- colour: whole, half, none
    function f_wash(c : signed(9 downto 0); w : std_logic_vector(1 downto 0)) return signed is
        variable v : signed(9 downto 0);
    begin
        for i in 0 to 8 loop
            v(i) := (c(i) and not w(0)) or (c(i + 1) and w(0) and not w(1));
        end loop;
        v(9) := c(9) and not w(1);
        return v;
    end function;

    -- 0 .. 63 -> its square / 32 (0 .. 124)
    function f_sq6(t : unsigned(5 downto 0)) return unsigned is
        type t_sq is array (0 to 63) of unsigned(6 downto 0);
        variable r : t_sq;
    begin
        for i in 0 to 63 loop
            r(i) := to_unsigned((i * i) / 32, 7);
        end loop;
        return r(to_integer(t));
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r16  is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_plan is array (0 to 4095) of std_logic_vector(7 downto 0);

    signal r_rs  : t_r16  := (others => (others => '0'));   -- syncs alignment (13 spare bits)
    signal r_pl  : t_plan := (others => (others => '0'));   -- the plan: row x 80 + column
    signal r_acc : t_r16  := (others => (others => '0'));   -- a cell row's running sums
    signal r_row : t_r16  := (others => (others => '0'));   -- the plan's next line: value and row difference, 80 pairs

    signal s_rs_q : std_logic_vector(15 downto 0) := (others => '0');
    signal s_plq  : std_logic_vector(7 downto 0)  := (others => '0');
    signal s_acq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_rwq  : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_rs  : signal is true;
    attribute no_rw_check of r_pl  : signal is true;
    attribute no_rw_check of r_acc : signal is true;
    attribute no_rw_check of r_row : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_vc   : std_logic_vector(1 downto 0) := "00";   -- lines a frame: 1080 / 720 / 576 / 480
    signal s_il   : std_logic := '0';                       -- interlaced: half the lines a field
    signal s_slow : std_logic := '0';                       -- 24 .. 30 fields a second (else 50 / 60)
    signal s_r50  : std_logic := '0';                       -- the 25 / 50 (24) family
    signal s_vstep : unsigned(2 downto 0) := "010";         -- 1080-line units a pixel, in halves
    signal s_wm1  : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_cm1  : unsigned(4 downto 0)  := to_unsigned(23, 5);     -- plan cell width - 1
    signal s_inc  : unsigned(15 downto 0) := to_unsigned(2731, 16);  -- plan rows a line, 0.16

    ---------------------------------------------------------------------------
    -- Generated avid
    ---------------------------------------------------------------------------
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_go   : std_logic;
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt  : unsigned(10 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Input side
    ---------------------------------------------------------------------------
    signal s1_y, s2_y, s3_y, s4_y : unsigned(9 downto 0) := (others => '0');
    signal s1_u, s2_u, s3_u, s4_u : unsigned(9 downto 0) := (others => '0');
    signal s1_v, s2_v, s3_v, s4_v : unsigned(9 downto 0) := (others => '0');
    signal s1_hs, s1_vs, s1_fn, s2_hs, s2_vs, s2_fn : std_logic := '0';
    signal s_av   : std_logic_vector(C_LAT - 1 downto 5) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';                                -- field start (no avid for 1024 clocks)
    signal s_x    : unsigned(10 downto 0) := (others => '0');        -- the pixel at t5
    signal s_ln   : unsigned(10 downto 0) := (others => '0');        -- the active line, 0 at the top
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal s_fc   : unsigned(12 downto 0) := (others => '0');        -- time, 1/60 s

    -- Osc
    signal o_ph   : unsigned(1 downto 0) := "00";
    signal o_vx   : unsigned(12 downto 0) := (others => '0');
    signal o_ra, o_rb, o_rc, o_op : unsigned(11 downto 0) := (others => '0');
    signal o_t    : unsigned(5 downto 0) := (others => '0');
    signal o_n    : std_logic := '0';
    signal o_s    : signed(7 downto 0) := (others => '0');
    signal o_acc  : signed(10 downto 0) := (others => '0');
    signal o_r    : unsigned(7 downto 0) := (others => '0');
    signal o_a8   : signed(7 downto 0) := (others => '0');
    signal o_ma, o_mb : unsigned(7 downto 0) := (others => '0');
    signal o_ok   : std_logic := '0';
    signal s4_oy  : unsigned(7 downto 0) := to_unsigned(16, 8);
    signal s4_ou, s4_ov : signed(7 downto 0) := (others => '0');

    -- level
    signal s5_y   : unsigned(9 downto 0) := (others => '0');
    signal s5_u, s5_v, s6_c : signed(9 downto 0) := (others => '0');
    signal s6_d   : signed(10 downto 0) := (others => '0');
    signal s7_pa  : signed(15 downto 0) := (others => '0');
    signal s7_pb  : signed(14 downto 0) := (others => '0');
    signal s7_ca  : signed(13 downto 0) := (others => '0');
    signal s7_cb  : signed(12 downto 0) := (others => '0');
    signal s8_p   : unsigned(18 downto 0) := (others => '0');
    signal s9_l   : unsigned(13 downto 0) := (others => '0');
    signal s8_c, s9_c : signed(9 downto 0) := (others => '0');
    signal s_l    : unsigned(9 downto 0) := (others => '0');
    signal s_u, s_v : signed(9 downto 0) := (others => '0');

    -- the 2 % / 98 % points
    signal s_lo   : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_hi   : unsigned(9 downto 0) := to_unsigned(940, 10);
    signal s_lot, s_hit : unsigned(9 downto 0) := (others => '0');
    signal s_clo, s_chi : unsigned(10 downto 0) := (others => '0');
    signal s_flo, s_fhi, s_blo, s_bhi, s_smp : std_logic := '0';
    signal s_sel  : unsigned(2 downto 0) := (others => '0');
    signal s_vpar : unsigned(1 downto 0) := "00";
    signal s_rng  : unsigned(9 downto 0) := to_unsigned(876, 10);
    signal s_g    : unsigned(8 downto 0) := to_unsigned(74, 9);      -- gain x 64, camera strength in it
    signal s_cg   : unsigned(6 downto 0) := to_unsigned(C_SAT, 7);   -- colour gain x 32, camera strength in it
    signal s_off  : unsigned(8 downto 0) := (others => '0');         -- the grey the picture fades to at K6 = 0

    -- serial multiplier / divider: a x b, or b / a
    signal m_go, m_dv, m_busy : std_logic := '0';
    signal m_a, m_d, m_hi : unsigned(11 downto 0) := (others => '0');
    signal m_b, m_lo : unsigned(15 downto 0) := (others => '0');
    signal m_cnt  : unsigned(3 downto 0) := (others => '0');

    -- control sequence
    signal st     : unsigned(5 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_h6   : unsigned(9 downto 0) := to_unsigned(1023, 10);
    signal s_k6   : unsigned(8 downto 0) := to_unsigned(256, 9);     -- camera strength 0 .. 256
    signal s_ff   : unsigned(1 downto 0) := "00";                    -- the first fields after power-up
    signal s_pgo  : std_logic := '0';

    -- plan: cells
    signal c_h    : unsigned(4 downto 0) := (others => '0');
    signal c_s    : unsigned(1 downto 0) := (others => '0');
    signal c_g, c_gp : unsigned(6 downto 0) := (others => '0');
    signal c_run, c_pre, c_v1, c_end, c_nr : std_logic := '0';
    signal c_ls   : unsigned(1 downto 0) := (others => '0');
    signal c_ln   : unsigned(3 downto 0) := (others => '0');
    signal c_cnt, c_fst, c_lst : std_logic := '0';
    signal s_fy   : unsigned(21 downto 0) := (others => '0');        -- plan rows, 6.16, of the line being prepared
    signal s_va, s_vb, s_vd : unsigned(11 downto 0) := (others => '0');
    signal s_adr, s_swa : unsigned(11 downto 0) := (others => '0');
    signal s_swd  : unsigned(7 downto 0) := (others => '0');
    signal s_swe  : std_logic := '0';
    signal s_cs   : unsigned(10 downto 0) := (others => '0');
    signal s_ac1, s_ca : unsigned(13 downto 0) := (others => '0');
    signal s_awe  : std_logic;
    signal s_sq1, s_sq2, s_rb : unsigned(7 downto 0) := (others => '0');
    signal s_df   : signed(8 downto 0) := (others => '0');
    signal s_stp  : signed(8 downto 0) := (others => '0');
    signal s_ma   : signed(8 downto 0) := (others => '0');
    signal s_mb   : unsigned(6 downto 0) := (others => '0');
    signal s_mp, s_mq : signed(15 downto 0) := (others => '0');
    signal s_rc   : unsigned(7 downto 0) := (others => '0');
    signal s_sum  : signed(16 downto 0) := (others => '0');
    signal s_rwa  : unsigned(7 downto 0) := (others => '0');
    signal s_rwd  : unsigned(9 downto 0) := (others => '0');
    signal s_rwe  : std_logic := '0';

    -- ENGINE memories
    type t_trc is array (0 to 2047) of std_logic_vector(15 downto 0);
    type t_ink is array (0 to 1023) of std_logic_vector(19 downto 0);
    type t_nea is array (0 to 2047) of std_logic;
    type t_set is array (0 to 255)  of std_logic_vector(15 downto 0);

    signal r_trc : t_trc := (others => (others => '0'));    -- the line above: trace number 7, run 9
    signal r_ink : t_ink := (others => (others => '0'));    -- its colour, two pixels a word
    signal r_nea : t_nea := (others => '0');                -- "an edge lies close to the left" on the line above
    -- five colour sets of 32: luma 6, Cb 5, Cr 5 bits
    constant C_SETS : t_set := (
        -- spectrum
        x"457D", x"517B", x"615A", x"6D39", x"7918", x"84F7", x"94D6", x"A0B5",
        x"A896", x"B478", x"BC59", x"C83B", x"D01C", x"DFFE", x"E7DF", x"DBA0",
        x"D3A1", x"CB83", x"BF64", x"B745", x"AF26", x"A307", x"9B28", x"9349",
        x"8769", x"7F8A", x"77CB", x"6FEB", x"6C2B", x"6C6A", x"6CA9", x"6CE9",
        -- ember
        x"3C46", x"4027", x"4427", x"4808", x"4FE8", x"53E9", x"57C9", x"5BAA",
        x"5FAA", x"638B", x"678B", x"6B6C", x"736B", x"7B4B", x"7F4A", x"874A",
        x"8B29", x"9329", x"9728", x"9F08", x"A307", x"AB07", x"AF06", x"B706",
        x"BF25", x"C725", x"CB44", x"D343", x"DB63", x"E362", x"E782", x"EF81",
        -- ice
        x"391E", x"3D1D", x"451D", x"491C", x"4D1C", x"551B", x"591B", x"611B",
        x"651A", x"691A", x"70F9", x"74F9", x"78F8", x"80F8", x"88F9", x"90D9",
        x"98D9", x"A0B9", x"A8B9", x"ACBA", x"B49A", x"BC9A", x"C47A", x"CC7B",
        x"D05B", x"D85C", x"DC3D", x"E03E", x"E41E", x"E81F", x"EFE0", x"F7E1",
        -- acid
        x"6039", x"6438", x"6C18", x"7418", x"7FF8", x"87F8", x"8BD8", x"93D8",
        x"9BD8", x"A3B8", x"ABB7", x"AF97", x"B398", x"B779", x"BB5A", x"BF3B",
        x"C33B", x"C71C", x"CAFD", x"CEFE", x"D2DF", x"D6BF", x"DAA0", x"DEC0",
        x"E2E0", x"E300", x"E700", x"EB20", x"EB40", x"EF61", x"F381", x"F3A1",
        -- violet
        x"3940", x"3D40", x"3D41", x"4141", x"4541", x"4942", x"4D42", x"5143",
        x"5543", x"5944", x"5D44", x"6144", x"6525", x"6905", x"6D06", x"70E6",
        x"74E6", x"78C7", x"7CA7", x"84A8", x"8888", x"8C68", x"9069", x"9868",
        x"A447", x"AC46", x"B446", x"C025", x"C824", x"D023", x"DC23", x"E402",
        others => x"0000");
    attribute no_rw_check of r_trc : signal is true;
    attribute no_rw_check of r_ink : signal is true;
    attribute no_rw_check of r_nea : signal is true;

    signal s_tq   : std_logic_vector(15 downto 0) := (others => '0');
    signal s_iq   : std_logic_vector(19 downto 0) := (others => '0');
    signal s_nq   : std_logic := '0';
    signal s_sq   : std_logic_vector(15 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- ENGINE: a field's settings
    ---------------------------------------------------------------------------
    type t_g4 is array (0 to 3) of unsigned(9 downto 0);
    signal e_g    : t_g4 := (others => (others => '0'));                          -- Trace, Run, Follow, Machine, eased; a ring
    signal e_dd   : signed(10 downto 0) := (others => '0');                       -- a glide's step
    signal e_cl   : std_logic_vector(2 downto 0) := "000";                        -- the timing the settings were made for
    signal e_i    : unsigned(1 downto 0) := "00";
    signal e_b    : unsigned(15 downto 0) := (others => '0');
    signal e_n    : unsigned(2 downto 0) := (others => '0');
    signal e_pt   : unsigned(4 downto 0) := to_unsigned(9, 5);                    -- pitch asked for, whole pixels
    signal e_p    : unsigned(9 downto 0) := to_unsigned(288, 10);                 -- pitch on its way there, 5.5
    signal e_pm   : signed(10 downto 0) := to_signed(-256, 11);                   -- 1 - pitch
    signal e_cw   : unsigned(4 downto 0) := to_unsigned(9, 5);                    -- pitch in whole pixels
    signal e_run  : unsigned(10 downto 0) := to_unsigned(414, 11);                -- Run in lines of the frame
    signal e_w0   : unsigned(11 downto 0) := to_unsigned(100, 12);                -- Follow: what holds a trace straight
    signal e_t1   : unsigned(9 downto 0) := to_unsigned(81, 10);                  -- pitch squared
    signal e_via  : std_logic := '0';
    signal e_ca0  : unsigned(9 downto 0) := (others => '0');                      -- the first column at the left edge
    signal e_cc0  : unsigned(8 downto 0) := (others => '0');
    signal e_mt   : unsigned(3 downto 0) := to_unsigned(8, 4);                    -- leak = mt / 16 / 2^ex a line
    signal e_ex   : unsigned(2 downto 0) := (others => '0');
    signal e_bd   : unsigned(2 downto 0) := (others => '0');                      -- Board, 0 = the picture's own colours
    signal e_own  : std_logic := '1';
    signal e_set  : unsigned(2 downto 0) := "010";
    signal e_ta   : unsigned(17 downto 0) := (others => '0');                     -- the pulses' clock, 4 periods

    -- a line's settings
    signal e_ls0  : std_logic;
    signal e_l0   : std_logic := '0';
    signal e_yc   : unsigned(10 downto 0) := (others => '0');                     -- line modulo Run
    signal e_yn   : signed(11 downto 0) := (others => '0');
    signal e_m0   : unsigned(3 downto 0) := (others => '0');                      -- runs so far
    signal e_br, e_bw : unsigned(6 downto 0) := (others => '0');                  -- base of the line read / written, x 16
    signal e_d    : unsigned(10 downto 0) := (others => '0');                     -- the line's rounding: its number, bits reversed
    signal e_par  : std_logic := '0';

    -- the walk
    signal w_q    : unsigned(1 downto 0) := "00";
    signal w_s    : unsigned(2 downto 0) := "111";
    signal w_p    : unsigned(6 downto 0) := (others => '0');
    signal w_c    : unsigned(4 downto 0) := (others => '0');
    signal w_on   : std_logic := '0';
    signal w_dq, w_ra : unsigned(9 downto 0) := (others => '0');
    signal w_rb   : signed(8 downto 0) := (others => '0');
    signal w_dx   : signed(10 downto 0) := (others => '0');
    signal w_ax   : unsigned(10 downto 0) := (others => '0');
    signal w_d    : signed(9 downto 0) := (others => '0');
    signal w_sg   : std_logic := '0';
    signal w_th, w_ty : unsigned(11 downto 0) := (others => '0');
    signal w_t    : signed(13 downto 0) := (others => '0');

    -- the divider
    signal k8_m   : unsigned(10 downto 0) := (others => '0');
    signal k8_t, k9_t, k10_t, k11_t, k12_t : unsigned(11 downto 0) := (others => '0');
    signal k9_n, k10_n, k11_n, k12_n : unsigned(11 downto 0) := (others => '0');
    signal k_s    : std_logic_vector(13 downto 8) := (others => '0');
    signal k10_q  : std_logic := '0';
    signal k11_q  : unsigned(1 downto 0) := (others => '0');
    signal k12_q  : unsigned(2 downto 0) := (others => '0');
    signal k13_q  : unsigned(3 downto 0) := (others => '0');

    -- the columns
    type t_n7 is array (9 to 18) of unsigned(6 downto 0);
    signal c7_a   : unsigned(9 downto 0) := (others => '0');
    signal c7_c   : unsigned(8 downto 0) := (others => '0');
    signal c_nw   : std_logic_vector(12 downto 7) := (others => '0');             -- a column's first pixel
    signal c8_x   : unsigned(8 downto 0) := (others => '0');
    signal c8_c   : std_logic_vector(1 downto 0) := "00";
    signal c_n    : t_n7 := (others => (others => '0'));                          -- the number a trace starting here gets
    signal c9_a, c9_b : signed(14 downto 0) := (others => '0');
    signal c10_h  : unsigned(10 downto 0) := (others => '0');
    signal c11_r  : unsigned(11 downto 0) := (others => '0');
    signal c12_r  : unsigned(10 downto 0) := (others => '0');
    signal c12_m  : unsigned(3 downto 0) := (others => '0');
    signal c13_e, c13_o : unsigned(4 downto 0) := (others => '0');
    signal c_hd   : std_logic_vector(18 downto 13) := (others => '0');            -- in a head
    signal c_fr   : std_logic_vector(18 downto 13) := (others => '0');            -- the trace starts here
    signal v14_o, v14_e : unsigned(4 downto 0) := (others => '0');
    signal v15_o, v15_e : unsigned(9 downto 0) := (others => '0');
    signal v16_d  : unsigned(10 downto 0) := (others => '0');
    signal v_up   : std_logic_vector(16 downto 14) := (others => '0');
    signal v_dk, v_on : std_logic_vector(22 downto 17) := (others => '0');

    -- the address
    signal a13_x  : unsigned(10 downto 0) := (others => '0');
    signal a14_p  : signed(11 downto 0) := (others => '0');
    signal a15_p, a16_a : unsigned(10 downto 0) := (others => '0');
    signal a19_w, a24_w, a19_n, a22_n : unsigned(10 downto 0) := (others => '0');

    -- the trace
    signal n14_k  : unsigned(3 downto 0) := (others => '0');
    signal n15_i  : unsigned(6 downto 0) := (others => '0');
    signal n16_i, n17_i, n18_i : unsigned(3 downto 0) := (others => '0');
    signal n18_q  : std_logic_vector(15 downto 0) := (others => '0');
    type t_i7 is array (19 to 24) of unsigned(6 downto 0);
    signal n_id   : t_i7 := (others => (others => '0'));
    signal n19_r  : unsigned(8 downto 0) := (others => '0');
    signal n20_r  : unsigned(7 downto 0) := (others => '0');

    -- the colour
    signal p_a    : unsigned(9 downto 0) := (others => '0');
    signal p_in1  : unsigned(9 downto 0) := (others => '0');
    signal p_l    : unsigned(10 downto 0) := (others => '0');
    signal p_ld   : signed(11 downto 0) := (others => '0');
    signal p_u, p_v : signed(9 downto 0) := (others => '0');
    signal p_cd   : signed(10 downto 0) := (others => '0');
    signal p_ty   : unsigned(7 downto 0) := (others => '0');
    signal p_tu, p_tv : signed(5 downto 0) := (others => '0');
    signal i18_q  : std_logic_vector(19 downto 0) := (others => '0');
    signal i19_h  : std_logic := '0';
    signal i19_y, i20_y, i21_y, i22_y, i23_y : unsigned(7 downto 0) := (others => '0');
    signal i19_u, i19_v, i20_v, i20_c, i21_c, i22_c, i23_c, i24_u : signed(5 downto 0) := (others => '0');
    signal i20_dy : signed(8 downto 0) := (others => '0');
    signal i20_dc : signed(6 downto 0) := (others => '0');
    signal i20_m  : unsigned(3 downto 0) := (others => '0');
    signal i20_e, i21_e : unsigned(2 downto 0) := (others => '0');
    signal i21_py : signed(12 downto 0) := (others => '0');
    signal i21_pc : signed(10 downto 0) := (others => '0');
    signal i22_sy : signed(19 downto 0) := (others => '0');
    signal i22_sc : signed(17 downto 0) := (others => '0');
    signal i25_u, i25_v, i27_u, i27_v, i29_v : signed(5 downto 0) := (others => '0');

    -- light
    signal l20_b  : std_logic := '0';
    signal l21_d  : unsigned(4 downto 0) := (others => '1');
    signal l22_m  : std_logic_vector(2 downto 0) := "000";                        -- groove, half groove, lit
    signal l_gp   : std_logic_vector(27 downto 23) := (others => '0');
    signal l22_b, l21_q : std_logic := '0';
    signal l_nw   : std_logic_vector(24 downto 22) := (others => '0');            -- the trace three pixels back is a narrow one
    signal l_nr   : std_logic_vector(24 downto 23) := (others => '0');            -- less than a pitch from its left edge
    signal l20_m, l21_s, l22_s : unsigned(5 downto 0) := (others => '0');
    signal l20_s  : unsigned(2 downto 0) := (others => '0');
    signal l20_o, l21_h, l21_o : std_logic := '0';
    signal l22_t, l23_f, l24_f : unsigned(7 downto 0) := (others => '0');
    signal l23_a, l23_b : std_logic_vector(1 downto 0) := "00";
    signal l23_c, l24_c, l25_c, l26_c : std_logic_vector(1 downto 0) := "00";
    signal l25_p, l25_r : unsigned(11 downto 0) := (others => '0');
    signal l26_l  : unsigned(10 downto 0) := (others => '0');
    type t_l11 is array (27 to 30) of unsigned(10 downto 0);
    signal l_l    : t_l11 := (others => (others => '0'));

    -- pulses
    signal u20_a, u21_f, u22_f : unsigned(7 downto 0) := (others => '0');
    signal u23_e, u24_e, u25_e : unsigned(5 downto 0) := (others => '0');
    signal u26_q  : unsigned(11 downto 0) := (others => '0');
    signal u27_z, u28_z : unsigned(9 downto 0) := (others => '0');

    -- the mix
    signal m25_i  : unsigned(6 downto 0) := (others => '0');
    signal m26_a  : unsigned(7 downto 0) := (others => '0');
    signal m28_q  : std_logic_vector(15 downto 0) := (others => '0');
    signal m28_b, m29_g, m29_h : unsigned(9 downto 0) := (others => '0');
    signal m29_y  : unsigned(5 downto 0) := (others => '0');
    signal m29_c, m29_v : signed(4 downto 0) := (others => '0');
    signal m30_y, m30_z : signed(13 downto 0) := (others => '0');
    signal m30_c  : signed(15 downto 0) := (others => '0');
    signal m31_y  : unsigned(11 downto 0) := (others => '0');
    signal m31_c, m32_u : signed(11 downto 0) := (others => '0');

    -- output
    signal s_ey   : unsigned(9 downto 0) := (others => '0');         -- the engine's light, 0 .. 1023
    signal s_eu, s_ev : signed(9 downto 0) := (others => '0');       -- its colour, Cb and Cr
    signal s_oy0, s_oy1, s_oy2, s_oyf : unsigned(9 downto 0) := (others => '0');
    signal s_ou0, s_ou1, s_ou2, s_ouf : signed(9 downto 0) := (others => '0');
    signal s_ov0, s_ov1, s_ov2, s_ovf : signed(9 downto 0) := (others => '0');
    signal s_out  : t_video_stream_yuv444_30b;

begin

    ---------------------------------------------------------------------------
    -- Timing class (free running)
    ---------------------------------------------------------------------------
    p_tid : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            case to_integer(unsigned(s_tid)) is
                when 0 | 4      => s_vc <= "11"; s_vstep <= "100"; s_wm1 <= to_unsigned(719, 11);  s_cm1 <= to_unsigned(8, 5);    -- 480
                when 8 | 12     => s_vc <= "10"; s_vstep <= "100"; s_wm1 <= to_unsigned(719, 11);  s_cm1 <= to_unsigned(8, 5);    -- 576
                when 5 | 6 | 14 => s_vc <= "01"; s_vstep <= "011"; s_wm1 <= to_unsigned(1279, 11); s_cm1 <= to_unsigned(15, 5);   -- 720p
                when others     => s_vc <= "00"; s_vstep <= "010"; s_wm1 <= to_unsigned(1919, 11); s_cm1 <= to_unsigned(23, 5);   -- 1080
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 8 | 1 | 2 | 10 => s_il <= '1';
                when others             => s_il <= '0';
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 2 | 4 | 6 | 10 | 14 => s_slow <= '0'; s_r50 <= '0';   -- 60 fields
                when 1 | 5 | 8 | 12          => s_slow <= '0'; s_r50 <= '1';   -- 50
                when 11 | 3 | 9              => s_slow <= '1'; s_r50 <= '1';   -- 25, 24
                when others                  => s_slow <= '1'; s_r50 <= '0';   -- 30
            end case;
            case to_integer(unsigned(s_tid)) is                                -- 45 x 65536 / lines a field
                when 0          => s_inc <= to_unsigned(12288, 16);
                when 4          => s_inc <= to_unsigned(6144, 16);
                when 8          => s_inc <= to_unsigned(10240, 16);
                when 12         => s_inc <= to_unsigned(5120, 16);
                when 5 | 6 | 14 => s_inc <= to_unsigned(4096, 16);
                when 1 | 2 | 10 => s_inc <= to_unsigned(5461, 16);
                when others     => s_inc <= to_unsigned(2731, 16);
            end case;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Generated avid. It starts 3 or 4 clocks after the source's first avid
    -- rise of the line, whichever keeps the hsync -> start parity at the
    -- source's usual value (saturating vote), and ends after the timing's
    -- width (or at hsync). The encoders pair Cb / Cr by counting from hsync.
    ---------------------------------------------------------------------------
    g_go <= '1' when (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') else '0';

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

            if g_go = '1' then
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
    -- Input latch, field start, counters
    ---------------------------------------------------------------------------
    p_in : process(clk)
    begin
        if rising_edge(clk) then
            s1_y  <= unsigned(data_in.y);
            s1_u  <= unsigned(data_in.v);              -- the hardware carries Cr on u and Cb on v
            s1_v  <= unsigned(data_in.u);
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            s2_y  <= s1_y;  s2_u <= s1_u;  s2_v <= s1_v;
            s2_hs <= s1_hs; s2_vs <= s1_vs; s2_fn <= s1_fn;
            s3_y  <= s2_y;  s3_u <= s2_u;  s3_v <= s2_v;
            s4_y  <= s3_y;  s4_u <= s3_u;  s4_v <= s3_v;
            s_av  <= s_av(C_LAT - 2 downto 5) & g_avid;

            s_fld <= '0';
            if g_avid = '1' then
                s_nav <= (others => '0');
            elsif s_nav(10) = '0' then
                s_nav <= s_nav + 1;
                if s_nav = 1023 then
                    s_fld <= '1';
                end if;
            end if;

            if g_avid = '1' and s_av(5) = '0' then
                s_x <= (others => '0');
            else
                s_x <= s_x + 1;                        -- (runs on after the line: later stages use its low bits)
            end if;
            if s_fld = '1' then
                s_ln <= (others => '0');
            elsif s_av(7) = '1' and s_av(6) = '0' then
                s_ln <= s_ln + 1;
            end if;

            s_wp <= s_wp + 1;
        end if;
    end process;

    -- syncs: written at t2, read so that s_rs_q is t(C_LAT - 1)
    p_rrs : process(clk)
    begin
        if rising_edge(clk) then
            r_rs(to_integer(s_wp)) <= "0000000000000" & s2_fn & s2_vs & s2_hs;
            s_rs_q <= r_rs(to_integer(s_wp - (C_LAT - 4)));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Osc: three travelling waves on a 4-pixel grid, one square table shared, summed and clipped into lights.
    -- The value of the group of four that began 8 pixels ago; before that the value at the line's start.
    ---------------------------------------------------------------------------
    p_osc : process(clk)
        variable v_y, v_x, v_r : unsigned(11 downto 0);
        variable v_q  : unsigned(7 downto 0);
        variable v_a  : unsigned(10 downto 0);
        variable v_v  : signed(9 downto 0);
        variable v_m, v_l : unsigned(6 downto 0);
        variable v_n  : std_logic;
    begin
        if rising_edge(clk) then
            -- the three phases at the line's start (1024 a period; the plan's row count is the height)
            v_y  := s_fy(21 downto 10);
            o_ra <= shift_right(v_y, 2) + s_fc(11 downto 0);
            o_rb <= not shift_right(v_y, 1) - s_fc(11 downto 0);
            o_rc <= shift_right(v_y, 1) + s_fc(12 downto 1);

            if g_go = '1' then
                o_ph <= "00";
            else
                o_ph <= o_ph + 1;
            end if;
            if g_avid = '0' then
                o_vx <= (others => '0');
            else
                o_vx <= o_vx + resize(s_vstep, 13);
            end if;
            -- the group in the pipe when the line starts is dropped
            if g_go = '1' then
                o_ok <= '0';
            elsif o_ph = 1 and g_avid = '1' and s_av(5) = '1' and s_x(2) = '1' then
                o_ok <= '1';
            elsif g_avid = '0' then
                o_ok <= '1';
            end if;

            case o_ph is
                when "00"   => v_r := o_ra; v_x := o_vx(12 downto 1);
                when "01"   => v_r := o_rb; v_x := shift_right(o_vx(12 downto 1), 1);
                when others => v_r := o_rc; v_x := shift_right(o_vx(12 downto 1), 2);
            end case;
            o_op <= v_r + v_x;

            -- up and down over half a period, then a parabola: 124 at the crest, 0 at the crossing
            if o_op(8) = '1' then v_q := not o_op(7 downto 0); else v_q := o_op(7 downto 0); end if;
            o_t <= not v_q(7 downto 2);
            o_n <= o_op(9);
            if o_n = '1' then
                o_s <= signed('1' & f_sq6(o_t)) + 4;                      -- -(124 - sq)
            else
                o_s <= to_signed(124, 8) - signed('0' & f_sq6(o_t));
            end if;
            -- colour: a slow up-and-down along the first two waves, as sign and size
            if o_ph = 1 then
                o_ma <= (o_op(9) xor o_op(10)) & (o_op(8 downto 2) xor (6 downto 0 => not o_op(9)));
            end if;
            if o_ph = 2 then
                o_mb <= (o_op(9) xor o_op(10)) & (o_op(8 downto 2) xor (6 downto 0 => not o_op(9)));
            end if;

            if o_ph = 2 then
                o_acc <= to_signed(13, 11);
            else
                o_acc <= o_acc + resize(o_s, 11);
            end if;
            -- the light's ramp, x 1.5, clipped at 0 and 160; the wave itself stays on it as a little shading
            v_a := resize(unsigned(o_acc(9 downto 0)), 11) + resize(unsigned(o_acc(9 downto 1)), 11);
            if o_ph = 2 then
                if o_acc(10) = '1' then
                    o_r <= (others => '0');
                elsif v_a(10 downto 8) /= "000" or (v_a(7) = '1' and v_a(6 downto 5) /= "00") then
                    o_r <= to_unsigned(160, 8);
                else
                    o_r <= v_a(7 downto 0);
                end if;
                o_a8 <= resize(shift_right(o_acc, 3), 8);
            end if;

            if o_ph = 3 then
                v_m := o_ma(6 downto 0); v_n := o_ma(7);
            else
                v_m := o_mb(6 downto 0); v_n := o_mb(7);
            end if;
            if o_r(7) = '1' or v_m < o_r(6 downto 0) then v_l := v_m; else v_l := o_r(6 downto 0); end if;
            if o_ok = '1' then
                if o_ph = 3 then
                    v_v := signed(resize(o_r, 10)) + resize(o_a8, 10) + 44;
                    if v_v < 16 then
                        s4_oy <= to_unsigned(16, 8);
                    elsif v_v > 235 then
                        s4_oy <= to_unsigned(235, 8);
                    else
                        s4_oy <= unsigned(v_v(7 downto 0));
                    end if;
                    s4_ou <= signed((not v_n) & (std_logic_vector(v_l) xor (6 downto 0 => not v_n)));
                end if;
                if o_ph = 0 then
                    s4_ov <= signed((not v_n) & (std_logic_vector(v_l) xor (6 downto 0 => not v_n)));
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Source, level, camera strength.  s_l = (y - lo) x gain + grey, 0 .. 1023 at t10; s_u, s_v beside it
    -- (one multiplier: u of the even pixel, v of the odd one, both held for the pair)
    ---------------------------------------------------------------------------
    p_lvl : process(clk)
        variable v_d : signed(10 downto 0);
        variable v_c : signed(16 downto 0);
    begin
        if rising_edge(clk) then
            if s_sw(4) = '1' then
                s5_y <= s4_oy & "00";
                s5_u <= resize(s4_ou, 10);
                s5_v <= resize(s4_ov, 10);
            else
                s5_y <= s4_y;
                s5_u <= signed((not s4_u(9)) & s4_u(8 downto 0));
                s5_v <= signed((not s4_v(9)) & s4_v(8 downto 0));
            end if;

            v_d := signed(resize(s5_y, 11)) - signed(resize(s_lo, 11));
            if v_d(10) = '1' then
                s6_d <= (others => '0');
            else
                s6_d <= v_d;
            end if;
            if s_x(0) = '0' then s6_c <= s5_u; else s6_c <= s5_v; end if;

            s7_pa <= f_mul(s6_d, s_g(4 downto 0));
            s7_pb <= f_mul(s6_d, s_g(8 downto 5));
            s7_ca <= f_mul(s6_c, s_cg(3 downto 0));
            s7_cb <= f_mul(s6_c, s_cg(6 downto 4));

            s8_p  <= unsigned(resize(s7_pa, 19)) + unsigned(shift_left(resize(s7_pb, 19), 5));
            v_c   := resize(s7_ca, 17) + shift_left(resize(s7_cb, 17), 4);
            if v_c(16 downto 14) = "000" or v_c(16 downto 14) = "111" then
                s8_c <= v_c(14 downto 5);
            else
                s8_c <= (9 => v_c(16), others => not v_c(16));
            end if;

            s9_l <= resize(s8_p(18 downto 6), 14) + resize(s_off, 14);
            s9_c <= s8_c;
            if s9_l(13 downto 10) /= "0000" then
                s_l <= (others => '1');
            else
                s_l <= s9_l(9 downto 0);
            end if;
            if s_x(0) = '0' then                      -- pixel 2m at t9 (s_x is t5: 2m + 4)
                s_u <= s9_c;
                s_v <= s8_c;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Auto level: every 8th pixel of every 4th line. One field counts the samples beyond each bound (too many
    -- = the bound moves out by 32), the next those beyond a line 8 inside it, or 32 inside it every other time
    -- (too few = it moves in by as much).
    ---------------------------------------------------------------------------
    p_srv : process(clk)
    begin
        if rising_edge(clk) then
            -- "enough" is 1024 samples at 1080p, 512 at 1080i / 720p, 256 / 128 at SD; half that for moving in
            case s_vc is
                when "00"   => s_sel <= '0' & s_il & s_vpar(0);
                when "01"   => s_sel <= '0' & '1' & s_vpar(0);
                when others => s_sel <= '1' & s_il & s_vpar(0);
            end case;
            s_smp <= '0';
            if s_av(5) = '1' and s_x(2 downto 0) = "000" and s_ln(1 downto 0) = "00" then
                s_smp <= '1';
            end if;
            s_blo <= '0';
            if s5_y < s_lot then s_blo <= '1'; end if;
            s_bhi <= '0';
            if s5_y > s_hit then s_bhi <= '1'; end if;
            if s_fld = '1' then
                s_clo <= (others => '0');
                s_chi <= (others => '0');
            elsif s_smp = '1' then
                if s_blo = '1' then s_clo <= s_clo + 1; end if;
                if s_bhi = '1' then s_chi <= s_chi + 1; end if;
            end if;
            -- the flags hold what the field reached
            if st = 2 then
                s_flo <= '0';
                s_fhi <= '0';
            else
                case s_sel is
                    when "000"  => s_flo <= s_flo or s_clo(10); s_fhi <= s_fhi or s_chi(10);
                    when "001"  => s_flo <= s_flo or s_clo(9);  s_fhi <= s_fhi or s_chi(9);
                    when "010"  => s_flo <= s_flo or s_clo(9);  s_fhi <= s_fhi or s_chi(9);
                    when "011"  => s_flo <= s_flo or s_clo(8);  s_fhi <= s_fhi or s_chi(8);
                    when "100"  => s_flo <= s_flo or s_clo(8);  s_fhi <= s_fhi or s_chi(8);
                    when "101"  => s_flo <= s_flo or s_clo(7);  s_fhi <= s_fhi or s_chi(7);
                    when "110"  => s_flo <= s_flo or s_clo(7);  s_fhi <= s_fhi or s_chi(7);
                    when others => s_flo <= s_flo or s_clo(6);  s_fhi <= s_fhi or s_chi(6);
                end case;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Serial multiplier (m_a x m_b -> m_hi & m_lo) and divider (m_b / m_a -> m_lo), 16 clocks
    ---------------------------------------------------------------------------
    p_mu : process(clk)
        variable v_a, v_b, v_s : unsigned(12 downto 0);
        variable v_r : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            if m_go = '1' then
                m_busy <= '1';
                m_cnt  <= (others => '1');
                m_hi   <= (others => '0');
                m_lo   <= m_b;
                m_d    <= m_a;
            elsif m_busy = '1' then
                m_cnt <= m_cnt - 1;
                if m_cnt = 0 then
                    m_busy <= '0';
                end if;
                if m_dv = '1' then
                    v_a := m_hi & m_lo(15);
                    v_r := resize(v_a, 14) - resize(m_d, 14);
                    if v_r(13) = '0' then
                        m_hi <= v_r(11 downto 0);
                        m_lo <= m_lo(14 downto 0) & '1';
                    else
                        m_hi <= v_a(11 downto 0);
                        m_lo <= m_lo(14 downto 0) & '0';
                    end if;
                else
                    v_b := (others => '0');
                    if m_lo(0) = '1' then
                        v_b := resize(m_d, 13);
                    end if;
                    v_s  := resize(m_hi, 13) + v_b;
                    m_hi <= v_s(12 downto 1);
                    m_lo <= v_s(0) & m_lo(15 downto 1);
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Once a field, in vertical blanking: the controls, the level's two bounds and its gain, the engine's settings,
    -- the plan's first line
    ---------------------------------------------------------------------------
    p_ctl : process(clk)
        variable v_k : unsigned(9 downto 0);
        variable v_d : signed(10 downto 0);
        variable v_c : std_logic_vector(4 downto 0);
    begin
        if rising_edge(clk) then
            m_go  <= '0';
            s_pgo <= '0';
            if s_fld = '1' then
                st <= to_unsigned(1, 6);
            else
                case to_integer(st) is
                    when 0 => null;
                    when 1 =>
                        if f_move(unsigned(registers_in(5)), s_h6) then
                            s_h6 <= unsigned(registers_in(5));
                        end if;
                        s_sw <= registers_in(6)(4 downto 0);
                        if s_slow = '1' then
                            s_fc <= s_fc + 2;
                        else
                            s_fc <= s_fc + 1;
                        end if;
                        if s_ff /= 3 then
                            s_ff <= s_ff + 1;
                        end if;
                        s_rng <= s_hi - s_lo;
                        st <= st + 1;
                    when 2 =>
                        s_k6 <= resize(s_h6(9 downto 2), 9) + resize(s_h6(9 downto 9), 9);
                        if s_vpar(0) = '0' then
                            if s_flo = '1' then
                                if s_lo < 96 then s_lo <= to_unsigned(64, 10); else s_lo <= s_lo - 32; end if;
                            end if;
                            if s_fhi = '1' then
                                if s_hi > 908 then s_hi <= to_unsigned(940, 10); else s_hi <= s_hi + 32; end if;
                            end if;
                        elsif s_vpar(1) = '0' then
                            if s_rng >= 212 then
                                if s_flo = '0' then s_lo <= s_lo + 8; end if;
                                if s_fhi = '0' then s_hi <= s_hi - 8; end if;
                            end if;
                        elsif s_rng >= 260 then
                            if s_flo = '0' then s_lo <= s_lo + 32; end if;
                            if s_fhi = '0' then s_hi <= s_hi - 32; end if;
                        end if;
                        s_vpar <= s_vpar + 1;
                        st <= st + 1;
                    when 3 =>
                        s_rng <= s_hi - s_lo;
                        if s_vpar(0) = '0' then
                            s_lot <= s_lo;
                            s_hit <= s_hi;
                        elsif s_vpar(1) = '0' then
                            s_lot <= s_lo + 8;
                            s_hit <= s_hi - 8;
                        else
                            s_lot <= s_lo + 32;
                            s_hit <= s_hi - 32;
                        end if;
                        st <= st + 1;
                    when 4 =>
                        m_a  <= resize(s_rng, 12);
                        m_b  <= to_unsigned(65472, 16);
                        m_dv <= '1';
                        m_go <= '1';
                        st   <= st + 1;
                    when 5 =>                                             -- gain x camera strength
                        if m_go = '0' and m_busy = '0' then
                            m_a  <= resize(m_lo(8 downto 0), 12);
                            m_b  <= resize(s_k6, 16);
                            m_dv <= '0';
                            m_go <= '1';
                            st   <= st + 1;
                        end if;
                    when 6 =>
                        if m_go = '0' and m_busy = '0' then
                            s_g  <= m_hi(0) & m_lo(15 downto 8);
                            m_a  <= to_unsigned(C_SAT, 12);
                            m_go <= '1';
                            st   <= st + 1;
                        end if;
                    when 7 =>
                        if m_go = '0' and m_busy = '0' then
                            s_cg <= m_lo(14 downto 8);
                            m_a  <= to_unsigned(430, 12);
                            m_go <= '1';
                            st   <= st + 1;
                        end if;
                    when 8 =>
                        if m_go = '0' and m_busy = '0' then
                            s_off <= to_unsigned(430, 9) - (m_hi(0) & m_lo(15 downto 8));
                            st    <= st + 1;
                        end if;
                    -- ENGINE. Trace, Run, Follow, Machine one after the other: the knob, then what it stands for
                    when 9 =>
                        e_cl <= s_vc & s_il;
                        if e_cl /= s_vc & s_il then
                            s_ff <= "00";                                 -- another timing: start over without gliding
                        end if;
                        e_i <= "00";
                        st  <= st + 1;
                    when 10 =>
                        case e_i is
                            when "00"   => v_k := unsigned(registers_in(0));
                            when "01"   => v_k := unsigned(registers_in(1));
                            when "10"   => v_k := unsigned(registers_in(2));
                            when others => v_k := unsigned(registers_in(7));
                        end case;
                        e_dd <= signed('0' & v_k) - signed('0' & e_g(0));
                        st   <= st + 1;
                    when 11 =>                                            -- within 3 counts it rests, else 1/8 (1/4) of the way
                        if s_ff = 3 then
                            v_d := e_dd + 3;
                            if e_dd(10) = '1' then v_d := e_dd; end if;
                            if e_dd(10 downto 2) = "000000000" or e_dd(10 downto 2) = "111111111" then
                                e_dd <= (others => '0');
                            elsif s_slow = '1' then
                                e_dd <= shift_right(v_d, 2);
                            else
                                e_dd <= shift_right(v_d, 3);
                            end if;
                        end if;
                        st <= st + 1;
                    when 12 =>
                        e_g(3) <= e_g(0) + unsigned(e_dd(9 downto 0));
                        e_g(0) <= e_g(1);
                        e_g(1) <= e_g(2);
                        e_g(2) <= e_g(3);
                        st     <= st + 1;
                    -- Trace 4 .. 30 pixels, Run 90 .. 1100 lines, Follow 60 .. 0.5: 2^(e.f) = (1 + f) x 2^e of the smallest.
                    -- Machine: n = 1 - it, the leak a line = 0.66 (n (n + 0.018) + 0.0018) x the lines a line stands for
                    when 13 =>
                        v_k := e_g(3);
                        if e_i(1) = '1' then v_k := not v_k; end if;
                        case e_i is
                            when "00"   => m_a <= to_unsigned(186, 12);
                            when "01"   => m_a <= to_unsigned(231, 12);
                            when "10"   => m_a <= to_unsigned(442, 12);
                            when others => m_a <= resize(v_k, 12);
                        end case;
                        if e_i = 3 then
                            m_b <= resize(v_k, 16) + 18;
                        else
                            m_b <= resize(v_k, 16);
                        end if;
                        m_dv <= '0';
                        m_go <= '1';
                        st   <= st + 1;
                    when 14 =>
                        if m_go = '0' and m_busy = '0' then
                            if e_i = 3 then
                                e_b <= (m_hi(4 downto 0) & m_lo(15 downto 5)) + 60;
                                e_n <= (others => '0');
                            else
                                e_b <= "0000000" & '1' & m_lo(15 downto 8);
                                e_n <= m_hi(2 downto 0);
                            end if;
                            st <= st + 1;
                        end if;
                    when 15 =>
                        if e_n /= 0 then
                            e_b <= e_b(14 downto 0) & '0';
                            e_n <= e_n - 1;
                        else
                            v_c := std_logic_vector(e_i) & s_vc & s_il;
                            case v_c is
                                when "00000" | "00001" => m_a <= to_unsigned(1990, 12);
                                when "00010" | "00011" => m_a <= to_unsigned(1327, 12);
                                when "00100" | "00101" | "00110" | "00111" => m_a <= to_unsigned(970, 12);
                                when "01000" | "01001" => m_a <= to_unsigned(1340, 12);
                                when "01010" | "01011" => m_a <= to_unsigned(893, 12);
                                when "01100" | "01101" => m_a <= to_unsigned(715, 12);
                                when "01110" | "01111" => m_a <= to_unsigned(596, 12);
                                when "10000" | "10001" => m_a <= to_unsigned(154, 12);
                                when "10010" | "10011" => m_a <= to_unsigned(103, 12);
                                when "10100" | "10101" => m_a <= to_unsigned(82, 12);
                                when "10110" | "10111" => m_a <= to_unsigned(68, 12);
                                when "11000" => m_a <= to_unsigned(676, 12);
                                when "11001" => m_a <= to_unsigned(1352, 12);
                                when "11010" | "11011" => m_a <= to_unsigned(1014, 12);
                                when "11100" => m_a <= to_unsigned(1267, 12);
                                when "11101" => m_a <= to_unsigned(2534, 12);
                                when "11110" => m_a <= to_unsigned(1521, 12);
                                when others  => m_a <= to_unsigned(3041, 12);
                            end case;
                            m_b  <= e_b;
                            m_go <= '1';
                            st   <= st + 1;
                        end if;
                    when 16 =>
                        if m_go = '0' and m_busy = '0' then
                            v_k := m_hi(5 downto 0) & m_lo(15 downto 12);
                            case e_i is
                                when "00" => e_pt  <= v_k(9 downto 5) + ("0000" & v_k(4));   -- whole pixels
                                when "01" => e_run <= m_hi(6) & v_k;
                                when "10" => e_w0  <= m_hi(7 downto 6) & v_k;
                                when others => null;
                            end case;
                            e_b <= m_hi(8 downto 0) & m_lo(15 downto 9);
                            if m_hi(11 downto 9) /= "000" then
                                e_b <= (others => '1');
                            end if;
                            e_i <= e_i + 1;
                            if e_i = 3 then
                                e_ex <= (others => '0');
                                st   <= st + 1;
                            else
                                st   <= to_unsigned(10, 6);
                            end if;
                        end if;
                    when 17 =>                                            -- the leak as mt / 16 / 2^ex
                        if e_b(15) = '0' and e_ex /= 7 then
                            e_b  <= e_b(14 downto 0) & '0';
                            e_ex <= e_ex + 1;
                        else
                            e_mt <= e_b(15 downto 12);
                            st   <= st + 1;
                        end if;
                    -- the pitch slides to its whole pixel by 1/32 of a pixel a field, 1/8 while it is far
                    when 18 =>
                        e_dd <= shift_left(signed(resize(e_pt, 11)), 5) - signed('0' & e_p);
                        st   <= st + 1;
                    when 19 =>
                        if s_ff = 3 then
                            if e_dd = 0 then
                                e_dd <= (others => '0');
                            elsif e_dd(10) = '0' then
                                if e_dd(9 downto 5) = "00000" then e_dd <= to_signed(1, 11); else e_dd <= to_signed(4, 11); end if;
                            else
                                if e_dd(9 downto 5) = "11111" then e_dd <= to_signed(-1, 11); else e_dd <= to_signed(-4, 11); end if;
                            end if;
                        end if;
                        st <= st + 1;
                    when 20 =>
                        e_p <= e_p + unsigned(e_dd(9 downto 0));
                        st  <= st + 1;
                    when 21 =>
                        e_pm <= to_signed(33, 11) + not signed('0' & e_p);
                        e_cw <= e_p(9 downto 5) + ("0000" & e_p(4));
                        st   <= st + 1;
                    when 22 =>
                        e_via <= '0';
                        if s_sw(1) = '1' and e_cw(4 downto 2) /= "000" then
                            e_via <= '1';
                        end if;
                        m_a  <= resize(e_cw, 12);
                        m_b  <= resize(e_cw, 16);
                        m_go <= '1';
                        st   <= st + 1;
                    -- the columns are laid out from the middle: half the width / pitch
                    when 23 =>
                        if m_go = '0' and m_busy = '0' then
                            e_t1 <= m_lo(9 downto 0);
                            m_a  <= resize(e_p, 12);
                            case s_vc is
                                when "00"   => m_b <= to_unsigned(30720, 16);
                                when "01"   => m_b <= to_unsigned(20480, 16);
                                when others => m_b <= to_unsigned(11520, 16);
                            end case;
                            m_dv <= '1';
                            m_go <= '1';
                            st   <= st + 1;
                        end if;
                    when 24 =>
                        if m_go = '0' and m_busy = '0' then
                            if m_hi(9 downto 0) = 0 then
                                e_ca0 <= (others => '0');
                                e_cc0 <= not m_lo(8 downto 0) + 1;
                            else
                                e_ca0 <= e_p - m_hi(9 downto 0);
                                e_cc0 <= not m_lo(8 downto 0);
                            end if;
                            e_b <= resize(unsigned(registers_in(3)) & "00", 16) + resize(unsigned(registers_in(3)) & '0', 16);
                            st  <= st + 1;
                        end if;
                    -- Board: six steps, a new one only when the knob is well inside it.  The pulses' clock.
                    when 25 | 26 =>
                        if s_ff /= 3 or ((e_b(9 downto 5) /= "00000" or e_b(12 downto 10) = 0) and (e_b(9 downto 5) /= "11111" or e_b(12 downto 10) = 5)) then
                            e_bd <= e_b(12 downto 10);
                        end if;
                        if unsigned(registers_in(4)(9 downto 3)) /= 0 and (st(0) = '1' or s_slow = '1') then
                            e_ta <= e_ta + resize(unsigned(registers_in(4)) & '0', 18);
                        end if;
                        st <= st + 1;
                    when 27 =>
                        if e_bd = 0 then
                            e_own <= '1';
                            e_set <= "010";                               -- its pulses use Ice
                        else
                            e_own <= '0';
                            e_set <= e_bd - 1;
                        end if;
                        s_pgo <= '1';                                     -- the plan's first line
                        st    <= (others => '0');
                    when others => st <= (others => '0');
                end case;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The plan. While a line is drawn the cells below it are summed (8 x 8 samples a cell; 8 x 4 on the
    -- interlaced SD timings), and the plan is worked out for the next line, a column at a time: 9 steps a cell.
    -- It is straight between cell centres both ways: that is what gives straight runs and sharp corners.
    ---------------------------------------------------------------------------
    p_rpl : process(clk)
    begin
        if rising_edge(clk) then
            if s_swe = '1' then
                r_pl(to_integer(s_swa)) <= std_logic_vector(s_swd);
            end if;
            s_plq <= r_pl(to_integer(s_adr));
        end if;
    end process;

    s_awe <= '1' when c_h = 1 and c_v1 = '1' and c_cnt = '1' else '0';

    p_racc : process(clk)
    begin
        if rising_edge(clk) then
            if s_awe = '1' then
                r_acc(to_integer('0' & c_gp)) <= "00" & std_logic_vector(s_ca);
            end if;
            s_acq <= r_acc(to_integer('0' & c_g));
        end if;
    end process;

    p_rrow : process(clk)
    begin
        if rising_edge(clk) then
            if s_rwe = '1' then
                r_row(to_integer(s_rwa)) <= "000000" & std_logic_vector(s_rwd);
            end if;
            s_rwq <= r_row(to_integer(w_p & w_s(2)));
        end if;
    end process;

    p_plan : process(clk)
        variable v_smp : std_logic;
        variable v_fy  : unsigned(22 downto 0);
        variable v_cy  : unsigned(16 downto 0);
        variable v_m8  : unsigned(7 downto 0);
        variable v_k   : signed(8 downto 0);
        variable v_e   : signed(8 downto 0);
        variable v_b   : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -------------------------------------------------------------------
            -- cells: c_h = the clock within a cell, 0 when the cell's first pixel is at t10; c_g = the column
            -------------------------------------------------------------------
            c_end <= '0';
            if (s_av(9) = '1' and s_av(10) = '0') or s_pgo = '1' then
                c_h   <= (others => '0');
                c_s   <= (others => '0');
                c_g   <= (others => '0');
                c_v1  <= '0';
                c_run <= '1';
                c_pre <= s_pgo;
            else
                if c_h = s_cm1 then
                    c_h  <= (others => '0');
                    c_s  <= (others => '0');
                    c_gp <= c_g;
                    if c_run = '1' then
                        c_g  <= c_g + 1;
                        c_v1 <= not c_pre;
                    end if;
                else
                    c_h <= c_h + 1;
                    if c_s = 2 then c_s <= (others => '0'); else c_s <= c_s + 1; end if;
                end if;
                if c_h = 8 then
                    if c_run = '1' and c_g(6) = '1' and c_g(4) = '1' then       -- one cell after the last
                        c_run <= '0';
                        c_v1  <= '0';
                        c_end <= '1';
                    end if;
                end if;
            end if;

            -------------------------------------------------------------------
            -- down the screen: s_fy is the line being prepared, one below the line being drawn
            -------------------------------------------------------------------
            v_cy := resize(s_fy(15 downto 0), 17) + resize(s_inc, 17);
            if s_fld = '1' then
                s_fy  <= resize(s_inc(15 downto 1), 22);
                s_va  <= (others => '0');
                s_vb  <= (others => '0');
                s_vd <= to_unsigned(80, 12);
                c_ls  <= (others => '0');
                c_ln  <= (others => '0');
                c_nr  <= '0';
            elsif c_end = '1' then
                s_fy <= (s_fy(21 downto 16) + v_cy(16 downto 16)) & v_cy(15 downto 0);
                if v_cy(16) = '1' then
                    s_va <= s_vb;
                    s_vb <= s_vd;
                    if s_fy(21 downto 16) /= C_GY - 2 then
                        s_vd <= s_vd + 80;
                    end if;
                end if;
                c_nr <= v_cy(16);
                if c_pre = '0' then
                    if c_nr = '1' then
                        c_ls <= (others => '0');
                        c_ln <= (others => '0');
                    elsif (s_vc = "00" and s_il = '0' and c_ls /= 2) or (s_vc = "01" and c_ls /= 1) then
                        c_ls <= c_ls + 1;
                    else
                        c_ls <= (others => '0');
                        if c_ln(3) = '0' then
                            c_ln <= c_ln + 1;
                        end if;
                    end if;
                end if;
            end if;
            c_cnt <= '0';
            if c_ls = 0 and c_ln(3) = '0' and not (s_vc(1) = '1' and s_il = '1' and c_ln(2) = '1') then
                c_cnt <= '1';
            end if;
            c_fst <= '0';
            if c_ln = 0 then c_fst <= '1'; end if;
            c_lst <= '0';
            if c_ln = 7 or (s_vc(1) = '1' and s_il = '1' and c_ln = 3) then c_lst <= '1'; end if;

            -------------------------------------------------------------------
            -- capture: a cell's eight samples on this line, then onto its sum over the lines above
            -------------------------------------------------------------------
            case s_vc is
                when "00"   => v_smp := c_s(0);
                when "01"   => v_smp := c_h(0);
                when others => v_smp := '1';
            end case;
            if c_h = 0 then
                s_cs <= (others => '0');
            elsif v_smp = '1' then
                s_cs <= s_cs + resize(s_l(9 downto 2), 11);
            end if;
            if c_fst = '1' then
                s_ac1 <= (others => '0');
            else
                s_ac1 <= unsigned(s_acq(13 downto 0));
            end if;
            if c_h = 0 then
                s_ca <= s_ac1 + resize(s_cs, 14);
            end if;

            -- ease: the store stays put until the mean is more than 8 away, then goes to within 8 of it, by 1/16 a
            -- field (1/8 at 24 .. 30 fields)
            if s_vc(1) = '1' and s_il = '1' then v_m8 := s_ca(12 downto 5); else v_m8 := s_ca(13 downto 6); end if;
            s_df <= signed(resize(v_m8, 9)) - signed(resize(s_rb, 9));
            if s_df(8) = '1' then
                v_k := to_signed(8, 9);
            elsif s_slow = '1' then
                v_k := to_signed(-1, 9);
            else
                v_k := to_signed(7, 9);
            end if;
            v_e := s_df + v_k;
            if s_slow = '1' then
                s_stp <= shift_right(v_e, 3);
            else
                s_stp <= shift_right(v_e, 4);
            end if;
            s_swe <= '0';
            if c_h = 3 then
                if s_ff /= 3 then
                    s_swd <= v_m8;
                else
                    s_swd <= s_rb + unsigned(s_stp(7 downto 0));
                end if;
                s_swa <= s_vb + resize(c_gp, 12);
                s_swe <= c_v1 and c_cnt and c_lst;
            end if;

            -------------------------------------------------------------------
            -- the next line, one column a cell. A, C = the two rows whose centres lie above and below the line:
            -- value = C + (A - C) x (1 - its place between them), and A - C itself
            -------------------------------------------------------------------
            if c_h = 0 then
                if s_fy(15) = '1' then v_b := s_vb; else v_b := s_va; end if;
            else
                if s_fy(15) = '1' then v_b := s_vd; else v_b := s_vb; end if;
            end if;
            s_adr <= v_b + resize(c_g, 12);
            s_sq1 <= unsigned(s_plq);
            s_sq2 <= s_sq1;
            if (c_h = 3 and s_fy(15) = '1') or (c_h = 4 and s_fy(15) = '0') then
                s_rb <= s_sq1;                                  -- the cell being summed, as it stands
            end if;
            if c_h = 4 then
                s_ma <= signed(resize(s_sq2, 9)) - signed(resize(s_sq1, 9));
                s_rc <= s_sq1;
            end if;
            s_mp  <= resize(f_mul(s_ma, not s_fy(12 downto 9)), 16);
            s_mq  <= resize(f_mul(s_ma, s_fy(15) & not s_fy(14 downto 13)), 16);
            s_sum <= signed(resize(s_rc & "0000000", 17)) + resize(s_mp, 17) + shift_left(resize(s_mq, 17), 4);
            s_rwe <= '0';
            if c_h = 7 or c_h = 8 then
                if c_h = 7 then
                    s_rwa <= c_g & '0';
                    s_rwd <= unsigned(s_sum(14 downto 5));
                else
                    s_rwa <= c_g & '1';
                    s_rwd <= '0' & unsigned(s_ma);
                end if;
                if c_run = '1' and (c_g(6) and c_g(4)) = '0' then
                    s_rwe <= '1';
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The walk along the line. When the next line's plan is ready, column 0 is loaded, w_t is brought to N x its row
    -- difference, and column 1 is loaded. On the line w_t gains one column's change every N pixels, from cell centre
    -- to cell centre, and w_ty = |slope across| + Follow changes at the centres. Both in the same units, / 4.
    ---------------------------------------------------------------------------
    p_walk : process(clk)
        variable v_a, v_b : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            -- a load, w_s = 0 .. 6: the value, then the row difference; w_d, w_ty, w_sg change at its end
            if w_s /= 7 then
                w_s <= w_s + 1;
            end if;
            w_dq <= unsigned(s_rwq(9 downto 0));
            if w_s = 2 then
                w_dx <= signed('0' & w_dq) - signed('0' & w_ra);
                w_ra <= w_dq;
            end if;
            if w_dx(10) = '1' then
                w_ax <= unsigned(not w_dx);
            else
                w_ax <= unsigned(w_dx);
            end if;
            -- cell height in lines / 16: 24, 16, 10.7, 12.8
            if s_vc(1) = '0' then v_a := w_ax; else v_a := shift_right(w_ax, 1); end if;
            case s_vc is
                when "00"   => v_b := shift_right(w_ax, 1);
                when "01"   => v_b := (others => '0');
                when "10"   => v_b := shift_right(w_ax, 2);
                when others => v_b := shift_right(w_ax, 3);
            end case;
            w_th <= resize(v_a, 12) + resize(v_b, 12);
            if w_s = 6 then
                w_ty <= w_th + e_w0;
                w_sg <= w_dx(10);
                w_d  <= resize(signed(w_dq(8 downto 0)), 10) - resize(w_rb, 10);
                w_rb <= signed(w_dq(8 downto 0));
                w_p  <= w_p + 1;
            end if;

            if c_end = '1' then
                w_q  <= "01";
                w_s  <= (others => '0');
                w_p  <= (others => '0');
                w_t  <= (others => '0');
                w_on <= '0';
            elsif w_q = 1 then
                w_c <= s_cm1;
                if w_s = 7 then
                    w_q <= "10";
                end if;
            elsif w_q = 2 then
                w_t <= w_t + resize(w_rb, 14);
                w_c <= w_c - 1;
                if w_c = 0 then
                    w_q <= "11";
                    w_s <= (others => '0');
                end if;
            elsif w_q = 3 then
                w_c <= shift_right(s_cm1, 1);
                if w_s = 7 then
                    w_q <= "00";
                end if;
            elsif s_av(6) = '1' then                      -- pixel x at t6 -> w_t at t7
                if w_on = '1' then
                    w_t <= w_t + resize(w_d, 14);
                end if;
                if w_c = 0 then                           -- the next pixel is at a cell centre
                    w_c  <= s_cm1;
                    w_on <= not (w_p(6) and w_p(4));
                else
                    w_c <= w_c - 1;
                end if;
                if w_c = 7 and w_on = '1' and (w_p(6) and w_p(4)) = '0' then
                    w_s <= (others => '0');
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- k = round(|T| / ty), 0 .. 9, and which way
    ---------------------------------------------------------------------------
    p_div : process(clk)
        variable v_r : unsigned(12 downto 0);
    begin
        if rising_edge(clk) then
            -- t8
            if w_t(13) = '1' then
                k8_m <= unsigned(not w_t(12 downto 2));
            else
                k8_m <= unsigned(w_t(12 downto 2));
            end if;
            k8_t <= w_ty;
            k_s  <= k_s(12 downto 8) & (w_t(13) xor w_sg);
            -- t9
            k9_n <= resize(k8_m, 12) + resize(k8_t(11 downto 1), 12);
            k9_t <= k8_t;
            -- t10
            v_r := ('0' & k9_n) - ('0' & k9_t(8 downto 0) & "000");
            if v_r(12) = '0' and k9_t(11 downto 9) = "000" then
                k10_n <= v_r(11 downto 0);
                k10_q <= '1';
            else
                k10_n <= k9_n;
                k10_q <= '0';
            end if;
            k10_t <= k9_t;
            -- t11
            v_r := ('0' & k10_n) - ('0' & k10_t(9 downto 0) & "00");
            if v_r(12) = '0' and k10_t(11 downto 10) = "00" then
                k11_n <= v_r(11 downto 0);
                k11_q <= k10_q & '1';
            else
                k11_n <= k10_n;
                k11_q <= k10_q & '0';
            end if;
            k11_t <= k10_t;
            -- t12
            v_r := ('0' & k11_n) - ('0' & k11_t(10 downto 0) & '0');
            if v_r(12) = '0' and k11_t(11) = '0' then
                k12_n <= v_r(11 downto 0);
                k12_q <= k11_q & '1';
            else
                k12_n <= k11_n;
                k12_q <= k11_q & '0';
            end if;
            k12_t <= k11_t;
            -- t13
            v_r := ('0' & k12_n) - ('0' & k12_t);
            if k12_q(2) = '1' and k12_q(1 downto 0) /= "00" then
                k13_q <= to_unsigned(9, 4);
            else
                k13_q <= k12_q & not v_r(12);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- A line's settings, taken as its first pixel passes t5
    ---------------------------------------------------------------------------
    e_ls0 <= s_av(5) and not s_av(6);

    p_line : process(clk)
        variable v_y : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            if s_il = '1' then v_y := to_signed(2, 12); else v_y := to_signed(1, 12); end if;
            e_yn <= signed('0' & e_yc) - signed('0' & e_run);
            if e_ls0 = '1' then
                e_br  <= e_bw;
                e_bw  <= e_bw - 1;
                e_l0  <= '0';
                e_par <= s_ln(0);
                for i in 0 to 10 loop
                    e_d(i) <= s_ln(10 - i);
                end loop;
                if s_ln = 0 then
                    e_l0 <= '1';
                    e_yc <= (others => '0');
                    e_m0 <= (others => '0');
                else
                    e_yc <= e_yc + unsigned(v_y(10 downto 0));
                end if;
            elsif e_yn(11) = '0' and s_av(6) = '1' and s_av(7) = '0' then
                e_yc <= unsigned(e_yn(10 downto 0));
                e_m0 <= e_m0 + 1;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The start columns. c7_a = the place in the column (5.5), c7_c = its number, 0 at the middle of the screen.
    -- A column starts a trace every Run lines, from a height of its own: r = (line + hash x Run / 64) modulo Run.
    ---------------------------------------------------------------------------
    p_col : process(clk)
        variable v_a : signed(10 downto 0);
        variable v_h : signed(16 downto 0);
        variable v_r : signed(12 downto 0);
        variable v_u : unsigned(5 downto 0);
        variable v_w : unsigned(6 downto 0);
        variable v_o : signed(6 downto 0);
    begin
        if rising_edge(clk) then
            -- t7
            v_a  := signed('0' & c7_a) + e_pm;
            c_nw <= c_nw(11 downto 7) & '0';
            if s_av(7) = '0' then
                c7_a <= e_ca0;
                c7_c <= e_cc0;
            elsif v_a(10) = '0' then
                c7_a <= unsigned(v_a(9 downto 0));
                c7_c <= c7_c + 1;
                c_nw(7) <= '1';
            else
                c7_a <= c7_a + 32;
            end if;
            -- t8: 19 x the number
            c8_x <= c7_c + shift_left(c7_c, 1) + shift_left(c7_c, 4);
            c8_c <= c7_c(3) & c7_c(0);
            -- t9, t10: hash x Run / 64
            v_u    := c8_x(5 downto 0) xor ('0' & c8_x(8 downto 4));
            v_u(5) := v_u(5) xor c8_c(1);
            c9_a   <= f_mul(signed('0' & e_run), v_u(2 downto 0));
            c9_b   <= f_mul(signed('0' & e_run), v_u(5 downto 3));
            c_n(9) <= (c8_x(8 downto 3) xor (c8_x(2 downto 0) & "000")) & c8_c(0);
            v_h    := resize(c9_a, 17) + shift_left(resize(c9_b, 17), 3);
            c10_h  <= unsigned(v_h(16 downto 6));
            -- t11, t12
            c11_r <= resize(c10_h, 12) + resize(e_yc, 12);
            v_r   := signed(resize(c11_r, 13)) - signed(resize(e_run, 13));
            c12_m <= e_m0;
            if v_r(12) = '0' then
                c12_r <= unsigned(v_r(10 downto 0));
                c12_m(0) <= not e_m0(0);
                c12_m(3) <= e_m0(3) xor e_m0(0);
            else
                c12_r <= c11_r(10 downto 0);
            end if;
            for i in 10 to 18 loop
                c_n(i) <= c_n(i - 1);
            end loop;
            -- t13: in a head, the first line of a trace, its number, the place in the head
            c_n(13) <= c_n(12) xor (c12_m(0) & c12_m(1) & c12_m(2) & c12_m(3) & c12_m(0) & c12_m(1) & '0');
            c_hd <= c_hd(17 downto 13) & '0';
            c_fr <= c_fr(17 downto 13) & e_l0;
            if c12_r(10 downto 5) = 0 and c12_r(4 downto 0) < e_cw then
                c_hd(13) <= '1';
            end if;
            if c12_r(10 downto 1) = 0 and (c12_r(0) = '0' or s_il = '1') then
                c_fr(13) <= '1';
            end if;
            c13_e <= c12_r(4 downto 0);
            if s_av(13) = '0' then
                c13_o <= e_ca0(9 downto 5);
            elsif c_nw(12) = '1' then
                c13_o <= (others => '0');
            else
                c13_o <= c13_o + 1;
            end if;

            -- the via: twice the distance from the head's middle, across and down, squared and summed; dark outside
            -- the circle above the middle, and in the hole
            v_w := '0' & c13_o & '1';
            v_o := signed(v_w) - signed(resize(e_cw, 7));
            if v_o(6) = '1' then v14_o <= unsigned(not v_o(4 downto 0)) + 1; else v14_o <= unsigned(v_o(4 downto 0)); end if;
            v_w := '0' & c13_e & '1';
            v_o := signed(v_w) - signed(resize(e_cw, 7));
            if v_o(6) = '1' then v14_e <= unsigned(not v_o(4 downto 0)) + 1; else v14_e <= unsigned(v_o(4 downto 0)); end if;
            v_up  <= v_up(15 downto 14) & v_o(6);
            v15_o <= unsigned(resize(f_mul(signed('0' & v14_o), v14_o), 10));
            v15_e <= unsigned(resize(f_mul(signed('0' & v14_e), v14_e), 10));
            v16_d <= resize(v15_o, 11) + resize(v15_e, 11);
            v_dk  <= v_dk(21 downto 17) & '0';
            if (v16_d > e_t1 and v_up(16) = '1') or v16_d < e_t1(9 downto 3) then
                v_dk(17) <= '1';
            end if;
            v_on  <= v_on(21 downto 17) & (c_hd(16) and e_via);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Where the trace comes from: x - k on the line above, held to the line; k = 0 in a head, twice as far on
    -- interlaced timings. Also the places the three stores are written at.
    ---------------------------------------------------------------------------
    p_adr : process(clk)
        variable v_k, v_b : unsigned(4 downto 0);
    begin
        if rising_edge(clk) then
            if s_av(13) = '0' then
                a13_x <= (others => '0');
            else
                a13_x <= a13_x + 1;
            end if;
            -- t14
            if c_hd(13) = '1' then
                v_k := (others => '0');
            elsif s_il = '1' then
                v_k := k13_q & '0';
            else
                v_k := '0' & k13_q;
            end if;
            if k_s(13) = '1' then
                a14_p <= signed('0' & a13_x) + signed(resize(v_k, 12));
            else
                a14_p <= signed('0' & a13_x) - signed(resize(v_k, 12));
            end if;
            -- t15. Twice k steps back a pixel wherever k rises by one, and would draw every edge there twice: interlaced
            -- timings wait at the last place instead until x - 2 k has caught up
            v_b := unsigned(a14_p(4 downto 0)) - a15_p(4 downto 0);
            if s_il = '1' and s_av(15) = '1' and v_b(4 downto 3) = "11" then
                null;
            elsif a14_p(11) = '1' then
                a15_p <= (others => '0');
            elsif unsigned(a14_p(10 downto 0)) > s_wm1 then
                a15_p <= s_wm1;
            else
                a15_p <= unsigned(a14_p(10 downto 0));
            end if;
            -- t16
            a16_a <= a15_p + (e_br & "0000");

            if s_av(19) = '0' then a19_w <= e_bw & "0000"; else a19_w <= a19_w + 1; end if;
            if s_av(24) = '0' then a24_w <= e_bw & "0000"; else a24_w <= a24_w + 1; end if;
            if s_av(19) = '0' then a19_n <= resize(e_cw, 11); else a19_n <= a19_n + 1; end if;
            if s_av(22) = '0' then a22_n <= (others => '0'); else a22_n <= a22_n + 1; end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The trace: number and run (in 2 units of the 1080-line picture; from 512 units on it goes round in the upper
    -- half, so the light at the upper end shows only once)
    ---------------------------------------------------------------------------
    p_rtrc : process(clk)
    begin
        if rising_edge(clk) then
            if s_av(19) = '1' then
                r_trc(to_integer(a19_w)) <= std_logic_vector(n_id(19)) & std_logic_vector(n19_r);
            end if;
            s_tq <= r_trc(to_integer(a16_a));
        end if;
    end process;

    p_trc : process(clk)
        variable v_i : unsigned(6 downto 0);
        variable v_r : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            -- the step: (2 + k) x lines, rounded with a value that is the same for a whole line
            if c_hd(13) = '1' then
                n14_k <= to_unsigned(2, 4);
            else
                n14_k <= k13_q + 2;
            end if;
            if s_vc = "00" and s_il = '0' then
                n15_i <= resize(n14_k & '0', 7);                                  -- 1080 lines: 2 / 8
            elsif s_vc = "01" then
                n15_i <= resize(n14_k & '0', 7) + resize(n14_k, 7);               -- 720: 3 / 8
            elsif s_vc(1) = '1' and s_il = '1' then
                n15_i <= n14_k & "000";                                           -- 240, 288: 8 / 8
            else
                n15_i <= resize(n14_k & "00", 7);                                 -- 540, 480, 576: 4 / 8
            end if;
            v_i   := n15_i + resize(e_d(10 downto 8), 7);
            n16_i <= v_i(6 downto 3);
            n17_i <= n16_i;
            n18_i <= n17_i;
            n18_q <= s_tq;
            -- t19
            v_r := ('0' & unsigned(n18_q(7 downto 0))) + resize(n18_i, 9);
            if c_fr(18) = '1' then
                n_id(19) <= c_n(18);
                n19_r    <= (others => '0');
                if e_l0 = '1' then
                    n19_r <= '1' & c_n(18)(6 downto 1) & "00";
                end if;
            else
                n_id(19) <= unsigned(n18_q(15 downto 9));
                n19_r    <= (n18_q(8) or v_r(8)) & v_r(7 downto 0);
            end if;
            for i in 20 to 24 loop
                n_id(i) <= n_id(i - 1);
            end loop;
            n20_r <= n19_r(7 downto 0);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The colour. The picture, two pixels at a time and softened across, leaks into the colour each trace brings
    -- down: c + (picture - c) x leak. The rounding is one value for the whole line, another on the next.
    ---------------------------------------------------------------------------
    p_rink : process(clk)
    begin
        if rising_edge(clk) then
            if s_av(24) = '1' and s_x(0) = '0' then
                r_ink(to_integer(a24_w(10 downto 1))) <= std_logic_vector(i23_y) & std_logic_vector(i24_u) & std_logic_vector(i23_c);
            end if;
            s_iq <= r_ink(to_integer(a16_a(10 downto 1)));
        end if;
    end process;

    p_ink : process(clk)
        variable v_s : unsigned(10 downto 0);
        variable v_c : signed(10 downto 0);
        variable v_y : signed(19 downto 0);
        variable v_z : signed(17 downto 0);
        variable v_e : unsigned(2 downto 0);
        variable v_d : unsigned(3 downto 0);
    begin
        if rising_edge(clk) then
            -- the picture (s_x(0) = '1': an even pixel at t10)
            if s_av(10) = '1' then
                if s_x(0) = '1' then
                    p_a <= s_l;
                else
                    v_s   := resize(p_a, 11) + resize(s_l, 11);
                    p_in1 <= v_s(10 downto 1);
                end if;
            end if;
            p_ld <= shift_left(signed(resize(p_in1, 12)), 1) - signed(resize(p_l, 12));
            if s_x(0) = '0' then
                if s_av(14) = '0' then
                    p_l <= p_in1 & '0';
                else
                    p_l <= p_l + unsigned(p_ld(11 downto 1));
                end if;
            end if;
            if s_x(0) = '1' then
                p_cd <= resize(s_u, 11) - resize(p_u, 11);
            else
                p_cd <= resize(s_v, 11) - resize(p_v, 11);
            end if;
            if s_av(11) = '1' and s_av(10) = '1' then
                if s_x(0) = '0' then
                    if s_av(12) = '0' then p_u <= s_u; else p_u <= p_u + resize(shift_right(p_cd, 2), 10); end if;
                else
                    if s_av(13) = '0' then p_v <= s_v; else p_v <= p_v + resize(shift_right(p_cd, 2), 10); end if;
                end if;
            end if;
            v_s := resize(p_l(10 downto 1), 11) + resize(e_d(9 downto 8), 11);
            if v_s(10) = '1' then p_ty <= (others => '1'); else p_ty <= v_s(9 downto 2); end if;
            v_d := e_d(9) & e_d(7) & e_d(10) & e_d(8);
            v_c := resize(p_u, 11) + signed(resize(v_d, 11));
            if v_c(10 downto 9) = "01" then p_tu <= to_signed(31, 6); else p_tu <= v_c(9 downto 4); end if;
            v_c := resize(p_v, 11) + signed(resize(v_d, 11));
            if v_c(10 downto 9) = "01" then p_tv <= to_signed(31, 6); else p_tv <= v_c(9 downto 4); end if;

            -- t19: the pair takes what one of its pixels brings, the left one on every other line
            i18_q <= s_iq;
            if s_x(0) /= e_par then
                if c_fr(18) = '1' then
                    i19_y <= p_ty;
                    i19_u <= p_tu;
                    i19_v <= p_tv;
                else
                    i19_y <= unsigned(i18_q(19 downto 12));
                    i19_u <= signed(i18_q(11 downto 6));
                    i19_v <= signed(i18_q(5 downto 0));
                end if;
                i19_h <= c_hd(18);
            end if;
            -- t20 (s_x(0) = '1': the pair's right pixel was at t19): light and Cb, then Cr
            i20_y  <= i19_y;
            i20_dy <= signed(resize(p_ty, 9)) - signed(resize(i19_y, 9));
            i20_v  <= i19_v;
            if s_x(0) = '1' then
                i20_c  <= i19_u;
                i20_dc <= resize(p_tu, 7) - resize(i19_u, 7);
                -- a head takes the picture's colour in fast: that averages the camera's noise out of the trace
                if i19_h = '1' and e_ex(2 downto 1) /= "00" then
                    i20_m <= to_unsigned(8, 4);
                    i20_e <= to_unsigned(1, 3);
                else
                    i20_m <= e_mt;
                    i20_e <= e_ex;
                end if;
            else
                i20_c  <= i20_v;
                i20_dc <= resize(p_tv, 7) - resize(i20_v, 7);
            end if;
            -- t21, t22, t23
            i21_y  <= i20_y;
            i21_c  <= i20_c;
            i21_e  <= i20_e;
            i21_py <= f_mul(i20_dy, i20_m);
            i21_pc <= f_mul(i20_dc, i20_m);
            i22_y  <= i21_y;
            i22_c  <= i21_c;
            v_e    := not i21_e;
            i22_sy <= shift_left(resize(i21_py, 20), to_integer(v_e));
            i22_sc <= shift_left(resize(i21_pc, 18), to_integer(v_e));
            v_y    := signed(resize(i22_y & e_d, 20)) + i22_sy;
            if s_x(0) = '0' then
                i23_y <= unsigned(v_y(18 downto 11));
            end if;
            v_z    := resize(i22_c & signed(e_d), 18) + i22_sc;
            i23_c  <= v_z(16 downto 11);
            i24_u  <= i23_c;
            if s_x(0) = '0' then
                i25_u <= i24_u;
                i25_v <= i23_c;
                i27_u <= i25_u;
                i27_v <= i25_v;
                i29_v <= i27_v;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Light: a dark groove where a trace begins, a lit edge beside it, plates that differ a little in tone and
    -- catch light at their upper end
    ---------------------------------------------------------------------------
    p_rnea : process(clk)
    begin
        if rising_edge(clk) then
            if s_av(22) = '1' then
                r_nea(to_integer(a22_n)) <= l22_b;
            end if;
            s_nq <= r_nea(to_integer(a19_n));
        end if;
    end process;

    p_lit : process(clk)
        variable v_l : unsigned(15 downto 0);
        variable v_a : unsigned(11 downto 0);
        variable v_x, v_y : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            -- t20, t21: pixels since the last edge
            l20_b <= '0';
            if s_av(20) = '1' and n_id(19) /= n_id(20) then
                l20_b <= '1';
            end if;
            if s_av(20) = '0' then
                l21_d <= (others => '1');
            elsif l20_b = '1' then
                l21_d <= (others => '0');
            elsif l21_d /= 31 then
                l21_d <= l21_d + 1;
            end if;
            -- t22: marks
            l22_m <= "000";
            if l21_d = 0 then
                l22_m <= "100";
            elsif l21_d = 1 then
                if s_vc(1) = '1' then l22_m <= "001"; else l22_m <= "010"; end if;
            elsif l21_d = 2 then
                l22_m <= "001";
            end if;
            l_gp <= l_gp(26 downto 23) & l22_m(2);
            -- "an edge lies less than a pitch to the left", kept for the line below. A trace is narrow when that is so
            -- one pitch to the right of its fourth pixel; the answer is there in time for its first. It ends a pitch on.
            l22_b <= '0';
            if l21_d < e_cw then
                l22_b <= '1';
            end if;
            l21_q <= s_nq;
            l_nr  <= l_nr(23) & l22_b;
            l_nw  <= l_nw(23 downto 22) & l_nw(22);
            if l21_d = 3 then
                l_nw(22) <= l21_q;
            elsif l_nr(24) = '0' then
                l_nw(22) <= '0';
            elsif l20_b = '1' and l21_d(4 downto 2) = "000" then
                l_nw(22) <= '1';
            end if;
            -- t20 .. t23: tone 0.92 .. 1.16 by the trace's number, + 0.3 x 2^(-run / 32), 1 = 128
            l20_m <= f_fall(n19_r(3 downto 0));
            l20_s <= n19_r(6 downto 4);
            l20_o <= n19_r(8) or n19_r(7);
            l21_s <= shift_right(l20_m, to_integer(l20_s(1 downto 0)));
            l21_h <= l20_s(2);
            l21_o <= l20_o;
            if l21_o = '1' then
                l22_s <= (others => '0');
            elsif l21_h = '1' then
                l22_s <= shift_right(l21_s, 4);
            else
                l22_s <= l21_s;
            end if;
            l22_t <= resize(n_id(21)(5 downto 1), 8) + 118;
            l23_f <= l22_t + resize(l22_s, 8);
            -- t23: what the marks make of it: (1, 1/2) + (1/8, 1/4), and what they add
            l23_a <= "10";
            l23_b <= "00";
            l23_c <= "00";
            if v_on(22) = '1' then
                l23_b <= "10";
                if v_dk(22) = '1' then
                    l23_a <= "00";
                else
                    l23_c <= "11";
                end if;
            elsif l22_m(2) = '1' then
                l23_b <= "10";
                l23_a <= '0' & not s_sw(2);
            elsif l22_m(1) = '1' then
                l23_a <= "01";
                l23_b <= '0' & not s_sw(2);
            elsif l22_m(0) = '1' then
                l23_b <= s_sw(2) & '0';
                l23_c <= s_sw(2) & not s_sw(2);
            end if;
            -- t24
            for i in 0 to 7 loop
                v_x(i) := '0';
                if i < 7 then v_x(i) := l23_a(0) and l23_f(i + 1); end if;
                v_x(i) := v_x(i) or (l23_a(1) and l23_f(i));
                v_y(i) := '0';
                if i < 6 then v_y(i) := l23_b(0) and l23_f(i + 2); end if;
                if i < 5 then v_y(i) := v_y(i) or (l23_b(1) and l23_f(i + 3)); end if;
            end loop;
            l24_f <= v_x + v_y;
            l24_c <= l23_c;
            -- t25 .. t27: the colour's light x that
            l25_p <= unsigned(resize(f_mul(signed('0' & i23_y), l24_f(3 downto 0)), 12));
            l25_r <= unsigned(resize(f_mul(signed('0' & i23_y), l24_f(7 downto 4)), 12));
            l25_c <= l24_c;
            v_l   := resize(l25_p, 16) + shift_left(resize(l25_r, 16), 4);
            l26_l <= v_l(15 downto 5);
            l26_c <= l25_c;
            case l26_c is
                when "00"   => v_y := to_unsigned(0, 8);
                when "01"   => v_y := to_unsigned(24, 8);
                when "10"   => v_y := to_unsigned(56, 8);
                when others => v_y := to_unsigned(160, 8);
            end case;
            v_a := resize(l26_l, 12) + resize(v_y, 12);
            l_l(27) <= v_a(10 downto 0);
            for i in 28 to 30 loop
                l_l(i) <= l_l(i - 1);
            end loop;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Pulses: every 512 units of run, on half the narrow traces, at four speeds; bright at the front, a tail behind
    ---------------------------------------------------------------------------
    p_pul : process(clk)
        variable v_t, v_c : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            -- t20: the clock x 0.75, 1, 1.25, 1.5
            v_t := e_ta(15 downto 8);
            case n_id(19)(3 downto 2) is
                when "00"   => v_c := not e_ta(17 downto 10);
                when "01"   => v_c := (others => '0');
                when "10"   => v_c := e_ta(17 downto 10);
                when others => v_c := e_ta(16 downto 9);
            end case;
            u20_a <= v_t + v_c;
            u21_f <= n20_r - u20_a;
            v_c   := n_id(21)(6) & n_id(21)(4) & n_id(21)(1) & "00000";
            u22_f <= u21_f + v_c;
            -- t23: its last quarter
            u23_e <= (others => '0');
            if u22_f(7 downto 6) = "11" and s_sw(0) = '1' and (n_id(22)(6) xor n_id(22)(5) xor n_id(22)(3)) = '1' then
                u23_e <= u22_f(5 downto 0);
            end if;
            u24_e <= u23_e;
            u25_e <= u24_e;
            u26_q <= unsigned(resize(f_mul(signed('0' & u25_e), u25_e), 12));
            u27_z <= resize(u26_q(11 downto 3), 10) + resize(u26_q(11 downto 6), 10);
            if l_nw(24) = '0' then
                u28_z <= (others => '0');
            elsif l_gp(27) = '1' then
                u28_z <= shift_right(u27_z, 1);
            else
                u28_z <= u27_z;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Own: the light and the picture's colour, + Ice x the pulse. Boards: a colour of the set x (light + pulse),
    -- its place in the set half by the trace's number, half by the colour's light.
    ---------------------------------------------------------------------------
    p_rset : process(clk)
    begin
        if rising_edge(clk) then
            s_sq <= C_SETS(to_integer(m26_a));
        end if;
    end process;

    p_mix : process(clk)
        variable v_g : unsigned(10 downto 0);
        variable v_i : unsigned(7 downto 0);
        variable v_c : signed(11 downto 0);
        variable v_p : signed(15 downto 0);
        variable v_u : signed(5 downto 0);
        variable v_m : unsigned(9 downto 0);
        variable v_w : std_logic_vector(1 downto 0);
        variable v_y : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            -- t25, t26: the place in the set
            if e_own = '1' then
                m25_i <= n_id(24)(6 downto 2) & "00";
            else
                m25_i <= resize(n_id(24)(6 downto 1), 7) + resize(i23_y(7 downto 2), 7);
            end if;
            v_i := resize(m25_i, 8);
            if v_i(7) = '1' then
                m26_a <= e_set & "11111";
            else
                m26_a <= e_set & v_i(6 downto 2);
            end if;
            m28_q <= s_sq;
            -- t28, t29: the set's share, 1 = 512
            if e_own = '1' then
                m28_b <= (others => '0');
            else
                m28_b <= resize(shift_right(l_l(27), 1), 10) + resize(shift_right(l_l(27), 4), 10);
            end if;
            v_g := resize(m28_b, 11) + resize(u28_z, 11);
            if v_g(10) = '1' then m29_g <= (others => '1'); else m29_g <= v_g(9 downto 0); end if;
            if s_x(0) = '0' then                          -- the pair's share, for Cb and for Cr
                if v_g(10) = '1' then m29_h <= (others => '1'); else m29_h <= v_g(9 downto 0); end if;
            end if;
            m29_y <= unsigned(m28_q(15 downto 10));
            if s_x(0) = '0' then                          -- the pair's left pixel at t28: Cb; Cr waits
                m29_c <= signed(m28_q(9 downto 5));
                m29_v <= signed(m28_q(4 downto 0));
            else
                m29_c <= m29_v;
            end if;
            -- t30: luma for every pixel; Cb, then Cr, both with the left pixel's share
            m30_y <= f_mul(signed('0' & m29_g), m29_y(2 downto 0));
            m30_z <= f_mul(signed('0' & m29_g), m29_y(5 downto 3));
            v_m := m29_h;
            v_p := resize(f_mul(signed('0' & v_m), unsigned(m29_c(3 downto 0))), 16);
            if m29_c(4) = '1' then
                v_p := v_p - shift_left(signed(resize(v_m, 16)), 4);
            end if;
            m30_c <= v_p;
            -- t31
            v_y := resize(unsigned(m30_z(12 downto 0)), 14) + resize(unsigned(m30_y(12 downto 3)), 14);
            if e_own = '1' then
                m31_y <= resize(l_l(30), 12) + v_y(13 downto 2);
            else
                m31_y <= v_y(13 downto 2);
            end if;
            if s_x(0) = '0' then v_u := i27_u; else v_u := i29_v; end if;
            if e_own = '0' then v_u := (others => '0'); end if;
            m31_c <= m30_c(15 downto 4) + (resize(v_u, 8) & "0000");
            -- t32: held to full scale; light past it washes the colour out
            v_w(0) := m31_y(11) or m31_y(10);
            v_w(1) := m31_y(11) or (m31_y(10) and (m31_y(9) or m31_y(8) or m31_y(7)));
            if v_w(0) = '1' then
                s_ey <= (others => not s_sw(3));
            else
                s_ey <= m31_y(9 downto 0) xor (9 downto 0 => s_sw(3));
            end if;
            v_c := m31_c;
            if v_c(11) /= v_c(10) or v_c(10) /= v_c(9) then
                v_c := (11 => v_c(11), 10 => v_c(11), 9 => v_c(11), others => not v_c(11));
            end if;
            m32_u <= v_c;
            if s_x(0) = '0' then
                s_eu <= f_wash(m32_u(9 downto 0), v_w) xor (9 downto 0 => s_sw(3));
                s_ev <= f_wash(v_c(9 downto 0), v_w) xor (9 downto 0 => s_sw(3));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Output: luma x 11/16 of the range (white 767), black / neutral outside the line, [1 2 1] / 4, gate
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_y  : unsigned(13 downto 0);
        variable v_s  : unsigned(11 downto 0);
        variable v_c  : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            -- C_E + 1
            if s_av(C_E) = '1' then                                           -- (outside the line the last pixel stays)
                v_y   := resize(s_ey, 14) + resize(s_ey & '0', 14) + resize(s_ey & "000", 14);
                s_oy0 <= v_y(13 downto 4);
                s_ou0 <= s_eu;
                s_ov0 <= s_ev;
            end if;
            -- C_E + 3
            s_oy1 <= s_oy0;
            v_s   := resize(s_oy0, 12) + resize(s_oy1 & '0', 12) + resize(s_oy2, 12) + 2;
            s_oyf <= v_s(11 downto 2);
            s_ou1 <= s_ou0;
            v_c   := resize(s_ou0, 12) + resize(s_ou1 & '0', 12) + resize(s_ou2, 12) + 2;
            s_ouf <= v_c(11 downto 2);
            s_ov1 <= s_ov0;
            v_c   := resize(s_ov0, 12) + resize(s_ov1 & '0', 12) + resize(s_ov2, 12) + 2;
            s_ovf <= v_c(11 downto 2);
            if s_av(C_E + 2) = '0' then                                       -- the first pixel is its own neighbour on the left, as the last is on the right
                s_oy2 <= s_oy0;
                s_ou2 <= s_ou0;
                s_ov2 <= s_ov0;
            else
                s_oy2 <= s_oy1;
                s_ou2 <= s_ou1;
                s_ov2 <= s_ov1;
            end if;

            -- C_E + 4 (inside the program U is Cb and V is Cr; the hardware has them the other way round)
            if s_av(C_LAT - 1) = '1' then
                s_out.y <= std_logic_vector(s_oyf + 64);
                s_out.u <= (not s_ovf(9)) & std_logic_vector(s_ovf(8 downto 0));
                s_out.v <= (not s_ouf(9)) & std_logic_vector(s_ouf(8 downto 0));
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= s_av(C_LAT - 1);
            s_out.field_n <= s_rs_q(2);
            s_out.vsync_n <= s_rs_q(1);
            s_out.hsync_n <= s_rs_q(0);
        end if;
    end process;

    data_out <= s_out;

end architecture;
