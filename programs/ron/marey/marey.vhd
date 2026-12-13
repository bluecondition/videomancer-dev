-- MAREY v0.1.0 - the past without a frame memory (concept round 11, 2026-12-12)
--
-- A frame of pixels does not fit in the block RAM, but the OUTLINE of what is in
-- it does: on every stored row (about 108 down the picture) the two ends of up
-- to three bright runs. Six such pictures are kept. Each of up to twelve moments
-- is the figure some time ago: its run ends slide between the two pictures either
-- side of that time and between the two stored rows either side of the scan line.
--
--   capture   one line in every few: runs of tone above the level (small gaps
--             bridged, short runs dropped), the three kept that continue the row
--             above (then the widest), written a row late so that a run nothing
--             above or below supports is left out
--   pictures  one memory, six pictures of 113 rows x 3 runs x (start, end) in
--             2-px cells; the newest is rewritten every field, one is kept every
--             few fields
--   scan      two sorted run lists are walked together: runs that overlap slide
--             as a pair, a run on its own closes toward its middle; what comes
--             out is joined where it overlaps. Used twice: between two pictures
--             (once a stored row, into a small memory) and between two stored
--             rows (every line, into the mask line)
--   mask      a line of 12-bit words, one bit a moment, holding only the run ENDS
--             (a toggle each); a running exclusive-or along the line is the set
--             of moments covering each cell. Two lines: one read, one painted.
--   colour    the covering set looks up two tables of sums (moments 1-6, 7-12;
--             red, green and blue, each stopping at white), filled once a field
--             from the hue memory; then the ground, the camera's shade on the
--             present figure, luma and colour differences

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture marey of program_top is

    constant C_SHD : natural := 7;          -- the shade factor's delay to the stage before the one that applies it

    type t_snap   is array (0 to 2047) of std_logic_vector(19 downto 0);
    type t_lc     is array (0 to 255)  of std_logic_vector(19 downto 0);
    type t_mask   is array (0 to 1023) of std_logic_vector(11 downto 0);
    type t_tab128 is array (0 to 127)  of std_logic_vector(15 downto 0);
    type t_tab256 is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_u10x3  is array (0 to 2) of unsigned(9 downto 0);
    type t_u11x3  is array (0 to 2) of unsigned(10 downto 0);
    type t_u7x6   is array (0 to 5) of unsigned(6 downto 0);
    type t_ch     is array (0 to 11) of std_logic_vector(3 downto 0);
    type t_hv     is array (0 to 7) of unsigned(9 downto 0);
    type t_sy     is array (1 to 6) of std_logic_vector(2 downto 0);
    type t_shd    is array (0 to C_SHD) of unsigned(5 downto 0);

    -- first word of each of the six pictures (113 rows of three runs)
    function f_base(p : unsigned(2 downto 0)) return unsigned is
    begin
        case to_integer(p) is
            when 0      => return to_unsigned(0, 11);
            when 1      => return to_unsigned(339, 11);
            when 2      => return to_unsigned(678, 11);
            when 3      => return to_unsigned(1017, 11);
            when 4      => return to_unsigned(1356, 11);
            when others => return to_unsigned(1695, 11);
        end case;
    end function;

    function f_dec6(p : unsigned(2 downto 0)) return unsigned is
    begin
        if p = 0 then
            return to_unsigned(5, 3);
        else
            return p - 1;
        end if;
    end function;

    function f_inc6(p : unsigned(2 downto 0)) return unsigned is
    begin
        if p = 5 then
            return to_unsigned(0, 3);
        else
            return p + 1;
        end if;
    end function;

    function f_hot(m : unsigned(3 downto 0)) return std_logic_vector is
        variable v : std_logic_vector(11 downto 0);
    begin
        v := (others => '0');
        for i in 0 to 11 loop
            if to_integer(m) = i then
                v(i) := '1';
            end if;
        end loop;
        return v;
    end function;

    constant C_HUE : t_tab256 := (
        x"03FF", x"03FF", x"03FF", x"03FF", x"03FF", x"03FF", x"03FF", x"03FF",
        x"03FF", x"03FF", x"03FF", x"03DF", x"037F", x"031F", x"02BF", x"025F",
        x"0200", x"01A0", x"0140", x"00E0", x"0080", x"0020", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0020", x"0080", x"00E0", x"0140", x"01A0",
        x"0200", x"025F", x"02BF", x"031F", x"037F", x"03DF", x"03FF", x"03FF",
        x"03FF", x"03FF", x"03FF", x"03FF", x"03FF", x"03FF", x"03FF", x"03FF",
        x"0000", x"0060", x"00C0", x"0120", x"0180", x"01E0", x"023F", x"029F",
        x"02FF", x"035F", x"03BF", x"03FF", x"03FF", x"03FF", x"03FF", x"03FF",
        x"03FF", x"03FF", x"03FF", x"03FF", x"03FF", x"03FF", x"03FF", x"03FF",
        x"03FF", x"03FF", x"03FF", x"03FF", x"03FF", x"03FF", x"03FF", x"03FF",
        x"03FF", x"039F", x"033F", x"02DF", x"027F", x"021F", x"01C0", x"0160",
        x"0100", x"00A0", x"0040", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0040", x"00A0",
        x"0100", x"0160", x"01C0", x"021F", x"027F", x"02DF", x"033F", x"039F",
        x"03FF", x"03FF", x"03FF", x"03FF", x"03FF", x"03FF", x"03FF", x"03FF",
        x"03FF", x"03FF", x"03FF", x"03FF", x"03FF", x"03FF", x"03FF", x"03FF",
        x"03FF", x"03FF", x"03FF", x"03FF", x"03FF", x"03FF", x"03BF", x"035F",
        x"02FF", x"029F", x"023F", x"01E0", x"0180", x"0120", x"00C0", x"0060",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000"
    );

    -- memories
    signal r_snap : t_snap := (others => (others => '0'));
    signal r_lc   : t_lc   := (others => (others => '0'));
    signal r_m0, r_m1 : t_mask := (others => (others => '0'));
    signal r_tr, r_tg, r_tb : t_tab128 := (others => (others => '0'));
    attribute no_rw_check : boolean;
    attribute no_rw_check of r_snap : signal is true;
    attribute no_rw_check of r_lc   : signal is true;
    attribute no_rw_check of r_m0   : signal is true;
    attribute no_rw_check of r_m1   : signal is true;
    attribute no_rw_check of r_tr   : signal is true;
    attribute no_rw_check of r_tg   : signal is true;
    attribute no_rw_check of r_tb   : signal is true;

    -- timing class
    signal s_tid    : std_logic_vector(3 downto 0) := (others => '0');
    signal s_ncell  : unsigned(9 downto 0) := to_unsigned(960, 10);
    signal s_step   : unsigned(3 downto 0) := to_unsigned(10, 4);
    signal s_finc   : unsigned(6 downto 0) := to_unsigned(26, 7);
    signal s_minrun : unsigned(3 downto 0) := to_unsigned(12, 4);
    signal s_mingap : unsigned(2 downto 0) := to_unsigned(6, 3);
    signal s_nrow   : unsigned(6 downto 0) := to_unsigned(108, 7);
    signal s_oix    : unsigned(6 downto 0) := to_unsigned(26, 7);
    signal s_oiy    : unsigned(7 downto 0) := to_unsigned(30, 8);
    signal s_tk     : unsigned(4 downto 0) := to_unsigned(19, 5);

    -- raster
    signal s1_y   : unsigned(9 downto 0) := (others => '0');
    signal s_av1, s1_hs, s1_vs, s1_fn : std_logic := '0';
    signal s_nav  : unsigned(10 downto 0) := "10000000000";    -- (the first line after loading starts a field)
    signal s_vb, s_vb1, s_lt, s_fld, s_slow : std_logic := '0';
    signal s_wcnt, s_wl : unsigned(11 downto 0) := (others => '0');
    signal c_j    : unsigned(3 downto 0) := (others => '0');
    signal c_row  : unsigned(6 downto 0) := (others => '0');
    signal c_cap  : std_logic;

    -- source
    signal o_x, o_y, o_d, o_ld : unsigned(13 downto 0) := (others => '0');
    signal o_pt   : unsigned(9 downto 0) := (others => '0');
    signal s2_l   : unsigned(9 downto 0) := (others => '0');
    signal s_avd  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_h    : unsigned(12 downto 0) := (others => '0');
    signal s_tone : unsigned(9 downto 0);
    signal r_min  : unsigned(9 downto 0) := (others => '1');
    signal r_max  : unsigned(9 downto 0) := (others => '0');

    -- capture
    signal c_ph, c_in, c_actq : std_logic := '0';
    signal c_x, c_s, c_e, c_w : unsigned(9 downto 0) := (others => '0');
    signal c_g    : unsigned(2 downto 0) := (others => '0');
    signal c_sub, c_sel : std_logic := '0';
    signal c_rs, c_re, c_rw : unsigned(9 downto 0) := (others => '0');
    signal c_key  : unsigned(10 downto 0) := (others => '0');
    signal k_s, k_e : t_u10x3 := (others => (others => '0'));
    signal k_key  : t_u11x3 := (others => (others => '0'));
    signal k_n    : unsigned(1 downto 0) := (others => '0');
    signal k_wk   : unsigned(1 downto 0) := (others => '0');
    signal k_wkey : unsigned(10 downto 0) := (others => '0');
    signal p_s, p_e : t_u10x3 := (others => (others => '0'));
    signal p_v, p_c, p_t : std_logic_vector(2 downto 0) := (others => '0');
    signal c_ws   : unsigned(3 downto 0) := (others => '0');
    signal c_wn   : unsigned(1 downto 0) := (others => '0');
    signal c_hp, c_fin, c_done : std_logic := '0';

    -- picture memory
    signal s_sn_we : std_logic := '0';
    signal s_sn_wa : unsigned(10 downto 0) := (others => '0');
    signal s_sn_wd : std_logic_vector(19 downto 0) := (others => '0');
    signal s_sn_q  : std_logic_vector(19 downto 0) := (others => '0');

    -- row memory (each moment's runs on the stored rows round the beam)
    signal s_lc_we : std_logic := '0';
    signal s_lc_wa : unsigned(7 downto 0) := (others => '0');
    signal s_lc_wd : std_logic_vector(19 downto 0) := (others => '0');
    signal s_lc_q  : std_logic_vector(19 downto 0) := (others => '0');

    -- the pictures' times
    signal t_frame : unsigned(6 downto 0) := (others => '0');
    signal t_stamp : t_u7x6 := (others => (others => '0'));
    signal t_ok    : std_logic_vector(5 downto 0) := (others => '0');
    signal t_w, t_start : unsigned(2 downto 0) := (others => '0');
    signal t_c, t_i : unsigned(4 downto 0) := (others => '0');

    -- a moment's place between two pictures
    signal u_p, u_pa, u_pb, u_i : unsigned(2 downto 0) := (others => '0');
    signal u_age, u_lo : unsigned(6 downto 0) := (others => '0');
    signal u_okq  : std_logic := '0';
    signal u_a    : unsigned(10 downto 0) := (others => '0');
    signal u_t    : unsigned(14 downto 0) := (others => '0');
    signal u_r    : unsigned(11 downto 0) := (others => '0');
    signal u_dn   : unsigned(10 downto 0) := (others => '0');
    signal u_f    : unsigned(5 downto 0) := (others => '0');
    signal u_k    : unsigned(2 downto 0) := (others => '0');

    -- jobs
    signal e_st   : unsigned(3 downto 0) := (others => '0');
    signal e_fsa, e_init, e_tp, e_lp, e_arm, e_last : std_logic := '0';
    signal e_b, e_tr : unsigned(6 downto 0) := (others => '0');
    signal e_r3   : unsigned(8 downto 0) := (others => '0');
    signal e_j    : unsigned(3 downto 0) := (others => '0');
    signal e_fy   : unsigned(7 downto 0) := (others => '0');
    signal e_m, e_tm : unsigned(3 downto 0) := (others => '0');
    signal e_wn   : unsigned(1 downto 0) := (others => '0');
    signal e_dr   : unsigned(2 downto 0) := (others => '0');
    signal e_pa, e_pb : unsigned(10 downto 0) := (others => '0');

    -- scan
    signal g_go, g_mode, g_inv, g_dn, g_em : std_logic := '0';
    signal g_f    : unsigned(5 downto 0) := (others => '0');
    signal g_s    : unsigned(2 downto 0) := (others => '0');
    signal g_ph   : unsigned(1 downto 0) := (others => '0');
    signal g_tl   : unsigned(2 downto 0) := (others => '0');
    signal g_ra, g_pa, g_pb : unsigned(10 downto 0) := (others => '0');
    signal g_ia, g_ib : unsigned(1 downto 0) := (others => '0');
    signal g_as, g_ae, g_bs, g_be : unsigned(9 downto 0) := (others => '0');
    signal g_av, g_bv, g_pv, g_cv : std_logic := '0';
    signal g_ua, g_ub, g_au, g_bu, g_sk, g_sk1 : std_logic := '0';
    signal g_case : std_logic_vector(1 downto 0) := "11";
    signal g_x0, g_x1, g_x0d, g_x0e, g_res : unsigned(9 downto 0) := (others => '0');
    signal g_d    : signed(10 downto 0) := (others => '0');
    signal g_p    : signed(17 downto 0) := (others => '0');
    signal g_os, g_cs, g_ce, g_es, g_ee : unsigned(9 downto 0) := (others => '0');

    -- mask lines
    signal s_bk   : std_logic := '0';
    signal m0_we, m1_we : std_logic;
    signal m0_ra, m1_ra, m0_wa, m1_wa : unsigned(9 downto 0);
    signal m0_wd, m1_wd : std_logic_vector(11 downto 0);
    signal m0_q, m1_q : std_logic_vector(11 downto 0) := (others => '0');
    signal k_ra, k_ee, k_a1, k_a2 : unsigned(9 downto 0) := (others => '0');
    signal k_v0, k_v1, k_v2, k_nx : std_logic := '0';
    signal k_q, k_bit : std_logic_vector(11 downto 0) := (others => '0');

    -- read-out
    signal a_avq2, d_s1, d_s2, d_act, d_ph : std_logic := '0';
    signal d_we   : std_logic;
    signal d_c    : unsigned(9 downto 0) := (others => '0');
    signal d_q    : std_logic_vector(11 downto 0);
    signal d_acc  : std_logic_vector(11 downto 0) := (others => '0');

    -- colour
    signal s_ct_ra : unsigned(6 downto 0);
    signal s_tr_q, s_tg_q, s_tb_q : std_logic_vector(15 downto 0) := (others => '0');
    signal s_tw_we : std_logic := '0';
    signal s_tw_a  : unsigned(6 downto 0) := (others => '0');
    signal s_tw_r, s_tw_g, s_tw_b : std_logic_vector(15 downto 0) := (others => '0');
    signal s_hr_a  : unsigned(7 downto 0) := (others => '0');
    signal s_hr_q  : std_logic_vector(15 downto 0) := (others => '0');
    signal x_sel   : std_logic_vector(11 downto 0) := (others => '0');
    signal x_now0, x_now1, x_now2, x_any0, x_any1, x_any2 : std_logic := '0';
    signal x_lr, x_lg, x_lb : unsigned(9 downto 0) := (others => '0');
    signal x_rs, x_gs, x_bs : unsigned(10 downto 0) := (others => '0');
    signal x_shg   : unsigned(5 downto 0) := to_unsigned(32, 6);
    signal x_ra, x_rb, x_ga, x_gb, x_ba, x_bb : unsigned(12 downto 0) := (others => '0');
    signal x_r4, x_g4, x_b4 : unsigned(15 downto 0) := (others => '0');
    signal x_y5    : unsigned(12 downto 0) := (others => '0');
    signal x_y9    : unsigned(13 downto 0) := (others => '0');
    signal x_b5, x_b6, x_y6 : unsigned(9 downto 0) := (others => '0');
    signal x_r6    : unsigned(12 downto 0) := (others => '0');
    signal h_v     : unsigned(4 downto 0) := (others => '0');
    signal h_p     : unsigned(10 downto 0) := (others => '0');
    signal h_sh    : t_shd := (others => (others => '0'));

    -- once a field
    signal q_s    : unsigned(3 downto 0) := (others => '0');
    signal q_ret  : unsigned(3 downto 0) := (others => '0');
    signal q_fsr  : std_logic := '0';
    signal q_clr  : std_logic := '0';
    signal q_cc   : unsigned(9 downto 0) := (others => '0');
    signal q_lvl, q_ml : unsigned(7 downto 0) := (others => '0');
    signal q_n, q_nm1 : unsigned(3 downto 0) := (others => '0');
    signal q_span : unsigned(10 downto 0) := (others => '0');
    signal q_twa  : unsigned(8 downto 0) := (others => '0');
    signal q_twn  : std_logic := '0';
    signal q_hue0 : unsigned(5 downto 0) := (others => '0');
    signal q_turn, q_hst : unsigned(7 downto 0) := (others => '0');
    signal q_kv   : unsigned(5 downto 0) := (others => '0');
    signal q_white, q_stack, q_hold, q_solid, s_osc, q_film, q_one : std_logic := '0';
    signal q_hv   : t_hv := (others => (others => '0'));
    signal q_hk   : unsigned(2 downto 0) := (others => '0');
    signal q_kp   : std_logic := '0';
    signal q_kr, q_ko : unsigned(9 downto 0) := (others => '0');
    signal s_kv   : unsigned(3 downto 0) := (others => '0');
    signal q_gn   : std_logic_vector(1 downto 0) := "00";
    signal q_dl   : unsigned(10 downto 0) := (others => '0');
    signal q_th   : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal q_lo   : unsigned(9 downto 0) := (others => '0');
    signal q_hi   : unsigned(9 downto 0) := (others => '1');
    signal q_ti   : unsigned(6 downto 0) := (others => '0');
    signal q_t0   : unsigned(14 downto 0) := (others => '0');
    signal q_num, q_quo : unsigned(11 downto 0) := (others => '0');
    signal q_den  : unsigned(3 downto 0) := (others => '0');
    signal q_rem  : unsigned(4 downto 0) := (others => '0');
    signal q_k    : unsigned(3 downto 0) := (others => '0');
    signal q_ma   : unsigned(17 downto 0) := (others => '0');
    signal q_mr   : unsigned(9 downto 0) := (others => '0');
    signal f_h, f_sg : std_logic := '0';
    signal f_i    : unsigned(5 downto 0) := (others => '0');
    signal f_ph   : unsigned(3 downto 0) := (others => '0');
    signal f_m    : unsigned(3 downto 0) := (others => '0');
    signal f_hm   : unsigned(7 downto 0) := (others => '0');
    signal f_hue  : unsigned(5 downto 0) := (others => '0');
    signal f_va, f_vb, f_vc : unsigned(9 downto 0) := (others => '0');
    signal f_ar, f_ag, f_ab : signed(13 downto 0) := (others => '0');
    signal f_q    : std_logic_vector(15 downto 0) := (others => '0');

    -- the program's own active window, output
    signal a_hsq, a_hsr, a_avq, a_avr, a_ph, a_arm, a_sel, a_par, a_avid : std_logic := '0';
    signal a_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal a_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal a_cnt, a_wm1 : unsigned(11 downto 0) := (others => '0');
    signal s_ch   : t_ch := (others => (others => '0'));
    signal s_syd  : t_sy := (others => (others => '0'));
    signal s_gv45, s_gv46, s_gv47, s_oav : std_logic := '0';
    signal s_osy  : std_logic_vector(2 downto 0) := (others => '0');
    signal s_qy, s_qy1, s_qy2, s_qb, s_qb1, s_qb2, s_qr, s_qr1, s_qr2 : unsigned(9 downto 0) := (others => '0');
    signal s_fy   : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_fb, s_fr : unsigned(9 downto 0) := to_unsigned(512, 10);

begin

    ---------------------------------------------------------------------------
    -- Timing class: cells across, lines between stored rows, rows a picture
    -- (s_tk: Twist's step a row, so that it spans the same time down any raster)
    ---------------------------------------------------------------------------
    p_tid : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            case to_integer(unsigned(s_tid)) is
                when 0 | 8 =>
                    s_ncell  <= to_unsigned(360, 10); s_step   <= to_unsigned(3, 4);  s_finc <= to_unsigned(85, 7);
                    s_minrun <= to_unsigned(5, 4);    s_mingap <= to_unsigned(2, 3);  s_oix  <= to_unsigned(68, 7);
                when 4 | 12 =>
                    s_ncell  <= to_unsigned(360, 10); s_step   <= to_unsigned(6, 4);  s_finc <= to_unsigned(43, 7);
                    s_minrun <= to_unsigned(5, 4);    s_mingap <= to_unsigned(2, 3);  s_oix  <= to_unsigned(68, 7);
                when 5 | 6 | 14 =>
                    s_ncell  <= to_unsigned(640, 10); s_step   <= to_unsigned(7, 4);  s_finc <= to_unsigned(37, 7);
                    s_minrun <= to_unsigned(8, 4);    s_mingap <= to_unsigned(4, 3);  s_oix  <= to_unsigned(38, 7);
                when 1 | 2 | 10 =>
                    s_ncell  <= to_unsigned(960, 10); s_step   <= to_unsigned(5, 4);  s_finc <= to_unsigned(51, 7);
                    s_minrun <= to_unsigned(12, 4);   s_mingap <= to_unsigned(6, 3);  s_oix  <= to_unsigned(26, 7);
                when others =>
                    s_ncell  <= to_unsigned(960, 10); s_step   <= to_unsigned(10, 4); s_finc <= to_unsigned(26, 7);
                    s_minrun <= to_unsigned(12, 4);   s_mingap <= to_unsigned(6, 3);  s_oix  <= to_unsigned(26, 7);
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 4      => s_nrow <= to_unsigned(80, 7);  s_oiy <= to_unsigned(137, 8); s_tk <= to_unsigned(26, 5);
                when 8 | 12     => s_nrow <= to_unsigned(96, 7);  s_oiy <= to_unsigned(114, 8); s_tk <= to_unsigned(21, 5);
                when 5 | 6 | 14 => s_nrow <= to_unsigned(103, 7); s_oiy <= to_unsigned(46, 8);  s_tk <= to_unsigned(20, 5);
                when 1 | 2 | 10 => s_nrow <= to_unsigned(108, 7); s_oiy <= to_unsigned(61, 8);  s_tk <= to_unsigned(19, 5);
                when others     => s_nrow <= to_unsigned(108, 7); s_oiy <= to_unsigned(30, 8);  s_tk <= to_unsigned(19, 5);
            end case;
            -- 1080p comes at 24 to 30 pictures a second: half the fields for the same time
            case to_integer(unsigned(s_tid)) is
                when 3 | 7 | 9 | 11 | 13 | 15 => s_slow <= '1';
                when others                  => s_slow <= '0';
            end case;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Raster: line starts, the blanking between fields, which lines are stored
    ---------------------------------------------------------------------------
    p_ras : process(clk)
        variable v_rise : std_logic;
    begin
        if rising_edge(clk) then
            s1_y  <= unsigned(data_in.y);
            s_av1 <= data_in.avid;
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            v_rise := data_in.avid and not s_av1;

            s_vb  <= '0';
            s_vb1 <= s_vb;
            if s_av1 = '1' then
                s_nav <= (others => '0');
            elsif s_nav(10) = '0' then
                s_nav <= s_nav + 1;
                if s_nav = 1023 then
                    s_vb <= '1';                              -- blanking between fields has begun
                end if;
            end if;

            if s_av1 = '1' then
                s_wcnt <= s_wcnt + 1;
            else
                if s_wcnt /= 0 then
                    s_wl <= s_wcnt;
                end if;
                s_wcnt <= (others => '0');
            end if;

            s_lt  <= '0';
            s_fld <= '0';
            if v_rise = '1' then
                s_lt <= '1';
                if s_nav(10) = '1' then
                    s_fld <= '1';
                    c_j   <= (others => '0');
                    c_row <= (others => '0');
                elsif c_j = s_step - 1 then
                    c_j <= (others => '0');
                    if c_row /= 127 then
                        c_row <= c_row + 1;
                    end if;
                else
                    c_j <= c_j + 1;
                end if;
            end if;
        end if;
    end process;

    c_cap  <= '1' when c_j = 0 and c_row < s_nrow else '0';
    s_tone <= s_h(12 downto 3);

    ---------------------------------------------------------------------------
    -- Source: the picture's luma, or the oscillator (three slow triangles),
    -- smoothed along the line; the field's tone range
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_ta, v_tb, v_tc : unsigned(8 downto 0);
        variable v_sum : unsigned(10 downto 0);
        variable v_hd  : signed(13 downto 0);
        variable v_hn  : signed(13 downto 0);
        variable v_x13 : unsigned(12 downto 0);
    begin
        if rising_edge(clk) then
            if data_in.avid = '1' and s_av1 = '1' then
                o_x <= o_x + resize(s_oix, 14);
                o_d <= o_d + resize(s_oix, 14);
            else
                o_x <= o_pt(8 downto 0) & "00000";
                o_d <= o_ld;
            end if;
            if data_in.avid = '1' and s_av1 = '0' then
                o_y <= o_y + resize(s_oiy, 14);
            elsif s_vb1 = '1' then
                o_y <= (not o_pt) & "0000";
            end if;
            o_ld <= o_y + (o_pt(8 downto 0) & "00000");
            if o_x(13) = '1' then v_ta := not o_x(12 downto 4); else v_ta := o_x(12 downto 4); end if;
            if o_y(13) = '1' then v_tb := not o_y(12 downto 4); else v_tb := o_y(12 downto 4); end if;
            if o_d(13) = '1' then v_tc := not o_d(12 downto 4); else v_tc := o_d(12 downto 4); end if;
            v_sum := resize(v_ta, 11) + resize(v_tb, 11) + resize(v_tc, 11);

            if s_osc = '1' then
                s2_l <= v_sum(10 downto 1);
            else
                s2_l <= s1_y;
            end if;
            s_avd <= s_avd(2 downto 0) & s_av1;

            -- one-pole smoothing along the line, started afresh on every line
            if s_avd(0) = '1' then
                if s_avd(1) = '0' then
                    s_h <= s2_l & "000";
                else
                    v_x13 := s2_l & "000";
                    v_hd  := signed(resize(v_x13, 14)) - signed(resize(s_h, 14));
                    v_hn  := signed(resize(s_h, 14)) + shift_right(v_hd, 2);
                    s_h  <= unsigned(v_hn(12 downto 0));
                end if;
            end if;

            -- the darkest and brightest tone of the field
            if s_fld = '1' then
                r_min <= (others => '1');
                r_max <= (others => '0');
            elsif s_avd(1) = '1' then
                if s_tone < r_min then
                    r_min <= s_tone;
                end if;
                if s_tone > r_max then
                    r_max <= s_tone;
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Capture: the runs of a stored row. Small gaps are bridged, short runs are
    -- dropped; three are kept in order across (a run that continues one of the
    -- row above goes before a new one, then the wider). A row is written when
    -- the next one is known: a run that nothing above or below overlaps is left out.
    ---------------------------------------------------------------------------
    p_cap : process(clk)
        variable v_act : std_logic;
        variable v_sub : std_logic;
        variable v_o   : std_logic_vector(2 downto 0);
        variable v_a   : unsigned(10 downto 0);
        variable v_i   : unsigned(1 downto 0);
        variable v_k   : integer range 0 to 2;
    begin
        if rising_edge(clk) then
            s_sn_we <= '0';
            c_sub   <= '0';
            c_sel   <= '0';
            c_done  <= '0';

            v_act  := s_avd(1) and c_cap;
            c_actq <= v_act;
            v_sub  := '0';
            if v_act = '1' then
                c_ph <= not c_ph;
                if c_ph = '1' then
                    c_x <= c_x + 1;
                    if s_tone > q_th then
                        if c_in = '0' then
                            c_in <= '1';
                            c_s  <= c_x;
                        end if;
                        c_e <= c_x + 1;
                        c_g <= (others => '0');
                    elsif c_in = '1' then
                        if c_g = s_mingap then
                            c_in  <= '0';
                            v_sub := '1';
                        else
                            c_g <= c_g + 1;
                        end if;
                    end if;
                end if;
            else
                c_ph <= '0';
                c_x  <= (others => '0');
                if c_in = '1' and c_actq = '0' then          -- the line ended inside a run
                    c_in  <= '0';
                    v_sub := '1';
                end if;
            end if;
            c_w <= c_e - c_s;
            if v_sub = '1' and c_w >= resize(s_minrun, 10) then
                c_sub <= '1';
                c_rs  <= c_s;
                c_re  <= c_e;
                c_rw  <= c_w;
            end if;

            -- does it continue a run of the row above? (that run is then supported from below)
            if c_sub = '1' then
                for k in 0 to 2 loop
                    if p_v(k) = '1' and c_rs < p_e(k) and p_s(k) < c_re then
                        v_o(k) := '1';
                    else
                        v_o(k) := '0';
                    end if;
                end loop;
                p_t   <= p_t or v_o;
                c_key <= (v_o(0) or v_o(1) or v_o(2)) & c_rw;
                c_sel <= '1';
            end if;

            -- the weakest of the three kept (ties to the left)
            v_a := k_key(0);
            v_i := "00";
            if k_key(1) < v_a then
                v_a := k_key(1);
                v_i := "01";
            end if;
            if k_key(2) < v_a then
                v_a := k_key(2);
                v_i := "10";
            end if;
            k_wk   <= v_i;
            k_wkey <= v_a;

            if c_sel = '1' then
                case k_n is
                    when "00" =>
                        k_s(0) <= c_rs; k_e(0) <= c_re; k_key(0) <= c_key;
                        k_n <= "01";
                    when "01" =>
                        k_s(1) <= c_rs; k_e(1) <= c_re; k_key(1) <= c_key;
                        k_n <= "10";
                    when "10" =>
                        k_s(2) <= c_rs; k_e(2) <= c_re; k_key(2) <= c_key;
                        k_n <= "11";
                    when others =>
                        if c_key > k_wkey then
                            -- the weakest goes, the ones to its right move down, the new one is the rightmost
                            if k_wk = "00" then
                                k_s(0) <= k_s(1); k_e(0) <= k_e(1); k_key(0) <= k_key(1);
                            end if;
                            if k_wk /= "10" then
                                k_s(1) <= k_s(2); k_e(1) <= k_e(2); k_key(1) <= k_key(2);
                            end if;
                            k_s(2) <= c_rs; k_e(2) <= c_re; k_key(2) <= c_key;
                        end if;
                end case;
            end if;

            -- a stored row has ended (or the field has): the row above goes to the memory,
            -- three words, its supported runs first; then this row becomes the row above
            if c_ws = 0 then
                if (c_actq = '1' and v_act = '0') or s_vb = '1' then
                    c_ws  <= to_unsigned(1, 4);
                    c_fin <= s_vb;
                end if;
            else
                c_ws <= c_ws + 1;
                case to_integer(c_ws) is
                    when 6 | 7 | 8 =>
                        v_k := to_integer(c_ws) - 6;
                        if c_hp = '1' and p_v(v_k) = '1' and (p_c(v_k) = '1' or p_t(v_k) = '1') then
                            s_sn_we <= '1';
                            s_sn_wd <= std_logic_vector(p_s(v_k)) & std_logic_vector(p_e(v_k));
                            c_wn    <= c_wn + 1;
                        end if;
                    when 9 | 10 | 11 =>
                        if c_hp = '1' and c_wn /= 3 then
                            s_sn_we <= '1';
                            s_sn_wd <= (others => '0');
                            c_wn    <= c_wn + 1;
                        end if;
                    when 12 =>
                        p_s <= k_s;
                        p_e <= k_e;
                        for k in 0 to 2 loop
                            if k < to_integer(k_n) and c_fin = '0' then
                                p_v(k) <= '1';
                            else
                                p_v(k) <= '0';
                            end if;
                            p_c(k) <= k_key(k)(10);
                        end loop;
                        p_t    <= "000";
                        k_n    <= "00";
                        c_hp   <= not c_fin;
                        c_wn   <= "00";
                        c_ws   <= (others => '0');
                        c_done <= c_fin;
                    when others =>
                        null;
                end case;
            end if;

            -- the write address runs on through the picture being taken
            if s_sn_we = '1' then
                s_sn_wa <= s_sn_wa + 1;
            end if;
            if s_fld = '1' then
                s_sn_wa <= f_base(t_w);
            end if;
        end if;
    end process;

    p_snap : process(clk)
    begin
        if rising_edge(clk) then
            if s_sn_we = '1' then
                r_snap(to_integer(s_sn_wa)) <= s_sn_wd;
            end if;
            s_sn_q <= r_snap(to_integer(g_ra));
        end if;
    end process;

    p_lc : process(clk)
    begin
        if rising_edge(clk) then
            if s_lc_we = '1' then
                r_lc(to_integer(s_lc_wa)) <= s_lc_wd;
            end if;
            s_lc_q <= r_lc(to_integer(g_ra(7 downto 0)));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Scan: two sorted run lists A and B walked together, a fraction f of the
    -- way from A to B. Heads that overlap are a pair (both ends slide); of a
    -- pair the run that ends first is done with, and the other stays to meet
    -- the next run across, so a run that splits in two (or two that merge)
    -- slides into both. A head wholly to the left of the other, never in a
    -- pair, is on its own and slides onto its own mirror image: it is there for
    -- the half of the way nearer to it and closes toward its middle. What comes
    -- out is in order across; where two overlap they are joined. A step is four
    -- clocks: the starts, the ends, the next A word, the next B word.
    ---------------------------------------------------------------------------
    p_scan : process(clk)
        variable v_q    : std_logic_vector(19 downto 0);
        variable v_qv   : std_logic;
        variable v_case : std_logic_vector(1 downto 0);
        variable v_ua, v_ub, v_sk : std_logic;
        variable v_sel  : std_logic_vector(2 downto 0);
        variable v_x0, v_x1 : unsigned(9 downto 0);
        variable v_sum  : signed(11 downto 0);
        variable v_un   : boolean;
    begin
        if rising_edge(clk) then
            if g_mode = '1' then
                v_q := s_sn_q;
            else
                v_q := s_lc_q;
            end if;
            if v_q(9 downto 0) = "0000000000" or g_inv = '1' then
                v_qv := '0';
            else
                v_qv := '1';
            end if;

            if g_av = '1' and g_bv = '1' then
                if g_bs >= g_ae then
                    v_case := "01";                           -- A's run lies wholly to the left
                elsif g_as >= g_be then
                    v_case := "10";                           -- B's run lies wholly to the left
                else
                    v_case := "00";                           -- a pair
                end if;
            elsif g_av = '1' then
                v_case := "01";
            elsif g_bv = '1' then
                v_case := "10";
            else
                v_case := "11";
            end if;
            -- which head is done with after this step; a run that has been in a pair is not also
            -- drawn on its own
            v_ua := '0';
            v_ub := '0';
            v_sk := '0';
            case v_case is
                when "00" =>
                    if g_ae <= g_be then v_ua := '1'; end if;
                    if g_be <= g_ae then v_ub := '1'; end if;
                when "01" =>
                    v_ua := '1';
                    v_sk := g_au;
                when "10" =>
                    v_ub := '1';
                    v_sk := g_bu;
                when others =>
                    null;
            end case;

            -- the two values to slide between: starts in a step's first clock, ends in its second
            if g_ph = "00" then
                v_sel := v_case & '0';
            else
                v_sel := g_case & '1';
            end if;
            case v_sel is
                when "000"  => v_x0 := g_as; v_x1 := g_bs;
                when "001"  => v_x0 := g_ae; v_x1 := g_be;
                when "010"  => v_x0 := g_as; v_x1 := g_ae;
                when "011"  => v_x0 := g_ae; v_x1 := g_as;
                when "100"  => v_x0 := g_be; v_x1 := g_bs;
                when others => v_x0 := g_bs; v_x1 := g_be;
            end case;
            g_x0 <= v_x0;
            g_x1 <= v_x1;

            -- x0 + (x1 - x0) * f / 64, three stages, always running
            g_d   <= signed(resize(g_x1, 11)) - signed(resize(g_x0, 11));
            g_x0d <= g_x0;
            g_p   <= g_d * signed(resize(g_f, 7));
            g_x0e <= g_x0d;
            v_sum := signed(resize(g_x0e, 12)) + resize(shift_right(g_p + 32, 6), 12);
            g_res <= unsigned(v_sum(9 downto 0));

            g_em <= '0';
            g_dn <= '0';
            v_un := false;
            case g_s is
                when "000" =>
                    g_ph <= "00";
                    if g_go = '1' then
                        g_pa <= e_pa;
                        g_pb <= e_pb;
                        g_ra <= e_pa;
                        g_cv <= '0';
                        g_pv <= '0';
                        g_s  <= "001";
                    end if;
                when "001" =>
                    g_ra <= g_pb;
                    g_s  <= "010";
                when "010" =>
                    g_as <= unsigned(v_q(19 downto 10));
                    g_ae <= unsigned(v_q(9 downto 0));
                    g_av <= v_qv;
                    g_au <= '0';
                    g_pa <= g_pa + 1;
                    g_ia <= "01";
                    g_s  <= "011";
                when "011" =>
                    g_bs <= unsigned(v_q(19 downto 10));
                    g_be <= unsigned(v_q(9 downto 0));
                    g_bv <= v_qv;
                    g_bu <= '0';
                    g_pb <= g_pb + 1;
                    g_ib <= "01";
                    g_s  <= "100";
                when "100" =>
                    case g_ph is
                        when "00" =>
                            g_case <= v_case;
                            g_ua   <= v_ua;
                            g_ub   <= v_ub;
                            g_sk   <= v_sk;
                            g_sk1  <= g_sk;
                            g_os   <= g_res;                  -- the step before's start
                            g_ra   <= g_pa;
                            if v_case = "11" then
                                g_s  <= "101";
                                g_tl <= "000";
                            else
                                g_ph <= "01";
                            end if;
                        when "01" =>
                            v_un := true;
                            g_ra <= g_pb;
                            g_ph <= "10";
                        when "10" =>
                            if g_ua = '1' then                -- A's run is done with
                                g_au <= '0';
                                if g_ia = 3 then
                                    g_av <= '0';
                                else
                                    g_as <= unsigned(v_q(19 downto 10));
                                    g_ae <= unsigned(v_q(9 downto 0));
                                    g_av <= v_qv;
                                    g_pa <= g_pa + 1;
                                    g_ia <= g_ia + 1;
                                end if;
                            elsif g_case = "00" then
                                g_au <= '1';                  -- it stays, and has been in a pair
                            end if;
                            g_ph <= "11";
                        when others =>
                            if g_ub = '1' then                -- B's run is done with
                                g_bu <= '0';
                                if g_ib = 3 then
                                    g_bv <= '0';
                                else
                                    g_bs <= unsigned(v_q(19 downto 10));
                                    g_be <= unsigned(v_q(9 downto 0));
                                    g_bv <= v_qv;
                                    g_pb <= g_pb + 1;
                                    g_ib <= g_ib + 1;
                                end if;
                            elsif g_case = "00" then
                                g_bu <= '1';
                            end if;
                            g_ph <= "00";
                    end case;
                when others =>
                    g_tl <= g_tl + 1;
                    case to_integer(g_tl) is
                        when 0 =>
                            v_un := true;
                        when 3 =>
                            if g_cv = '1' then                -- the last run out
                                g_em <= '1';
                                g_es <= g_cs;
                                g_ee <= g_ce;
                                g_cv <= '0';
                            end if;
                        when 4 =>
                            g_dn <= '1';
                            g_s  <= "000";
                        when others =>
                            null;
                    end case;
            end case;

            -- the run of the step before (start in g_os, end in g_res): there at all? joined to the one held?
            if v_un then
                if g_pv = '1' and g_sk1 = '0' and g_os < g_res then
                    if g_cv = '1' and g_os <= g_ce then
                        if g_res > g_ce then
                            g_ce <= g_res;
                        end if;
                    else
                        if g_cv = '1' then
                            g_em <= '1';
                            g_es <= g_cs;
                            g_ee <= g_ce;
                        end if;
                        g_cs <= g_os;
                        g_ce <= g_res;
                        g_cv <= '1';
                    end if;
                end if;
                if g_s = "100" then
                    g_pv <= '1';
                else
                    g_pv <= '0';
                end if;
            end if;

            if q_fsr /= e_fsa then                            -- a new field: start afresh
                g_s  <= "000";
                g_em <= '0';
                g_dn <= '0';
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Jobs. Every line: for each moment, a scan between its two stored rows
    -- into the mask line of the NEXT line. Once a stored row, in the time left
    -- over: for each moment, find the two pictures either side of its age (the
    -- age grows from moment to moment and, with Twist, from row to row), then a
    -- scan between them into the row memory, two rows ahead of the beam.
    ---------------------------------------------------------------------------
    p_eng : process(clk)
        variable v_ai  : unsigned(6 downto 0);
        variable v_r   : unsigned(11 downto 0);
        variable v_a12 : unsigned(11 downto 0);
        variable v_t16 : unsigned(15 downto 0);
        variable v_n16 : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            g_go    <= '0';
            s_lc_we <= '0';
            u_age   <= t_frame - t_stamp(to_integer(u_p));
            u_okq   <= t_ok(to_integer(u_p));

            if s_lt = '1' and e_arm = '1' then
                e_lp <= '1';                                  -- a line has begun: paint the next
            end if;
            if s_vb = '1' then
                e_arm <= '0';
            end if;

            -- a run of a moment on a stored row (three at most)
            if g_em = '1' and g_mode = '1' and e_wn /= 3 then
                s_lc_we <= '1';
                s_lc_wa <= e_tm & e_tr(1 downto 0) & e_wn;
                s_lc_wd <= std_logic_vector(g_es) & std_logic_vector(g_ee);
                e_wn    <= e_wn + 1;
            end if;

            case to_integer(e_st) is
                when 0 =>
                    if e_tp = '1' and (e_init = '1' or e_lp = '0') then
                        u_p  <= t_start;
                        u_i  <= "000";
                        e_st <= to_unsigned(1, 4);
                    elsif e_lp = '1' and e_init = '0' then
                        e_st <= to_unsigned(8, 4);
                    end if;

                when 1 =>
                    e_st <= to_unsigned(2, 4);                -- (the picture's age is on its way)

                when 2 =>
                    v_ai  := u_a(10 downto 4);
                    v_n16 := shift_left(resize(u_age, 11), 4);
                    if u_i = 0 then
                        u_pa  <= u_p;
                        u_pb  <= u_p;
                        u_f   <= (others => '0');
                        u_lo  <= u_age;
                        g_inv <= not u_okq;
                        if u_a <= v_n16 or u_okq = '0' then
                            e_st <= to_unsigned(5, 4);        -- no older than the newest picture
                        else
                            u_p  <= f_dec6(u_p);
                            u_i  <= "001";
                            e_st <= to_unsigned(1, 4);
                        end if;
                    elsif u_okq = '0' then
                        e_st <= to_unsigned(5, 4);            -- nothing older has been taken yet
                    elsif v_ai < u_age then
                        -- between the picture before and this one
                        u_pb <= u_p;
                        u_r  <= '0' & (u_a - (u_lo & "0000"));
                        u_dn <= (u_age - u_lo) & "0000";
                        u_k  <= "000";
                        e_st <= to_unsigned(3, 4);
                    else
                        u_pa <= u_p;
                        u_pb <= u_p;
                        u_lo <= u_age;
                        if u_i = 5 then
                            e_st <= to_unsigned(5, 4);        -- older than the oldest: the oldest
                        else
                            u_p  <= f_dec6(u_p);
                            u_i  <= u_i + 1;
                            e_st <= to_unsigned(1, 4);
                        end if;
                    end if;

                when 3 =>
                    -- how far between the two, in 64ths (six steps)
                    v_r := u_r(10 downto 0) & '0';
                    if v_r >= ('0' & u_dn) then
                        u_r <= v_r - ('0' & u_dn);
                        u_f <= u_f(4 downto 0) & '1';
                    else
                        u_r <= v_r;
                        u_f <= u_f(4 downto 0) & '0';
                    end if;
                    u_k <= u_k + 1;
                    if u_k = 5 then
                        e_st <= to_unsigned(5, 4);
                    end if;

                when 5 =>
                    e_pa <= f_base(u_pa) + resize(e_r3, 11);
                    e_st <= to_unsigned(6, 4);

                when 6 =>
                    e_pb   <= f_base(u_pb) + resize(e_r3, 11);
                    g_f    <= u_f;
                    g_mode <= '1';
                    g_go   <= '1';
                    e_wn   <= "00";
                    e_st   <= to_unsigned(7, 4);

                when 7 =>
                    if g_dn = '1' then
                        e_dr <= "000";
                        e_st <= to_unsigned(9, 4);
                    end if;

                when 8 =>
                    e_pa <= "000" & e_m & e_b(1 downto 0) & "00";
                    e_pb <= "000" & e_m & (e_b(1 downto 0) + 1) & "00";
                    if e_last = '1' then
                        g_f <= (others => '0');
                    else
                        g_f <= e_fy(7 downto 2);
                    end if;
                    g_mode <= '0';
                    g_inv  <= '0';
                    g_go   <= '1';
                    e_st   <= to_unsigned(7, 4);

                when 9 =>
                    e_dr <= e_dr + 1;
                    if g_mode = '1' then
                        if e_wn /= 3 then                     -- the row memory's unused words
                            s_lc_we <= '1';
                            s_lc_wa <= e_tm & e_tr(1 downto 0) & e_wn;
                            s_lc_wd <= (others => '0');
                            e_wn    <= e_wn + 1;
                        end if;
                        if e_dr = 3 then
                            e_st <= to_unsigned(10, 4);
                        end if;
                    elsif e_dr = 5 then                       -- the mask line's last toggles
                        e_st <= to_unsigned(10, 4);
                    end if;

                when others =>
                    e_st <= to_unsigned(0, 4);
                    if g_mode = '1' then
                        if e_tm = q_nm1 then
                            e_tm <= (others => '0');
                            e_tr <= e_tr + 1;
                            e_r3 <= e_r3 + 3;
                            if q_twn = '1' then
                                v_t16 := ('0' & u_t) - resize(q_ti, 16);
                                if v_t16(15) = '1' then
                                    v_t16 := (others => '0');
                                end if;
                            else
                                v_t16 := ('0' & u_t) + resize(q_ti, 16);
                                if v_t16(15) = '1' then
                                    v_t16 := (others => '1');
                                end if;
                            end if;
                            u_t <= v_t16(14 downto 0);
                            u_a <= v_t16(14 downto 4);
                            if e_init = '1' then
                                if e_tr = 1 then
                                    e_init <= '0';
                                    e_lp   <= '1';
                                    e_arm  <= '1';
                                end if;
                            else
                                e_tp <= '0';
                            end if;
                        else
                            e_tm  <= e_tm + 1;
                            v_a12 := ('0' & u_a) + ('0' & q_dl);
                            if v_a12(11) = '1' then
                                u_a <= (others => '1');
                            else
                                u_a <= v_a12(10 downto 0);
                            end if;
                        end if;
                    elsif e_m = q_nm1 then
                        e_m  <= (others => '0');
                        e_lp <= '0';
                        -- the next line to paint
                        if e_j = s_step - 1 then
                            e_j  <= (others => '0');
                            e_fy <= (others => '0');
                            if e_last = '0' then
                                e_b <= e_b + 1;
                                if e_b + 2 = s_nrow then
                                    e_last <= '1';
                                end if;
                                if e_tr < s_nrow then
                                    e_tp <= '1';
                                end if;
                            end if;
                        else
                            e_j  <= e_j + 1;
                            e_fy <= e_fy + resize(s_finc, 8);
                        end if;
                    else
                        e_m  <= e_m + 1;
                        e_st <= to_unsigned(8, 4);
                    end if;
            end case;

            -- a new field, whatever the engine was doing (it is idle by then unless something
            -- went wrong, and then this is the restart): rows 0 and 1 first, then line 0
            if q_fsr /= e_fsa then
                e_fsa  <= q_fsr;
                e_st   <= (others => '0');
                g_go   <= '0';
                e_b    <= (others => '0');
                e_j    <= (others => '0');
                e_fy   <= (others => '0');
                e_last <= '0';
                e_tr   <= (others => '0');
                e_r3   <= (others => '0');
                e_tm   <= (others => '0');
                e_m    <= (others => '0');
                u_t    <= q_t0;
                u_a    <= q_t0(14 downto 4);
                e_init <= '1';
                e_tp   <= '1';
                e_lp   <= '0';
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Mask lines. A run of moment m toggles bit m at its first cell and at the
    -- cell after its last; the read-out's running exclusive-or along the line
    -- is then the set of moments over each cell. One line is read (and wiped
    -- behind the read) while the other is painted for the next line.
    ---------------------------------------------------------------------------
    p_tog : process(clk)
    begin
        if rising_edge(clk) then
            k_v0 <= '0';
            if g_em = '1' and g_mode = '0' then
                k_ra <= g_es;
                if g_es < s_ncell then
                    k_v0 <= '1';
                end if;
                k_ee <= g_ee;
                k_nx <= '1';
            elsif k_nx = '1' then
                k_ra <= k_ee;
                if k_ee < s_ncell then
                    k_v0 <= '1';
                end if;
                k_nx <= '0';
            end if;
            k_a1 <= k_ra;
            k_v1 <= k_v0;
            k_a2 <= k_a1;
            k_v2 <= k_v1;
            if s_bk = '0' then
                k_q <= m1_q;
            else
                k_q <= m0_q;
            end if;
            k_bit <= f_hot(e_m);
        end if;
    end process;

    d_we  <= d_act and d_ph;
    m0_ra <= d_c when s_bk = '0' else k_ra;
    m1_ra <= k_ra when s_bk = '0' else d_c;
    m0_we <= '1' when q_clr = '1' else d_we when s_bk = '0' else k_v2;
    m0_wa <= q_cc when q_clr = '1' else d_c when s_bk = '0' else k_a2;
    m0_wd <= (others => '0') when q_clr = '1' or s_bk = '0' else k_q xor k_bit;
    m1_we <= '1' when q_clr = '1' else k_v2 when s_bk = '0' else d_we;
    m1_wa <= q_cc when q_clr = '1' else k_a2 when s_bk = '0' else d_c;
    m1_wd <= (others => '0') when q_clr = '1' or s_bk = '1' else k_q xor k_bit;
    d_q   <= m0_q when s_bk = '0' else m1_q;

    p_m0 : process(clk)
    begin
        if rising_edge(clk) then
            if m0_we = '1' then
                r_m0(to_integer(m0_wa)) <= m0_wd;
            end if;
            m0_q <= r_m0(to_integer(m0_ra));
        end if;
    end process;

    p_m1 : process(clk)
    begin
        if rising_edge(clk) then
            if m1_we = '1' then
                r_m1(to_integer(m1_wa)) <= m1_wd;
            end if;
            m1_q <= r_m1(to_integer(m1_ra));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Read-out: a cell every two clocks, from two clocks after the program's
    -- own active window opens
    ---------------------------------------------------------------------------
    p_disp : process(clk)
    begin
        if rising_edge(clk) then
            a_avq2 <= a_avid;
            d_s1   <= a_avid and not a_avq2;
            d_s2   <= d_s1;
            if d_s2 = '1' then
                d_act <= '1';
                d_c   <= (others => '0');
                d_ph  <= '0';
                d_acc <= (others => '0');
            else
                d_ph <= not d_ph;                             -- (runs on, so the last cells reach the output)
                if d_ph = '1' then
                    if d_act = '1' then
                        d_acc <= d_acc xor d_q;
                        if d_c = s_ncell - 1 then
                            d_act <= '0';
                        else
                            d_c <= d_c + 1;
                        end if;
                    else
                        d_acc <= (others => '0');             -- past the line's end: the ground
                    end if;
                end if;
            end if;
            if s_lt = '1' then
                s_bk <= not s_bk;                             -- the line just painted is the one now read
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Colour tables: for every set of moments 1-6 and every set of moments
    -- 7-12 the sum of their colours (red, green, blue; white = 1023). A cell
    -- reads one of each.
    ---------------------------------------------------------------------------
    s_ct_ra <= unsigned('0' & x_sel(5 downto 0)) when d_ph = '1' else unsigned('1' & x_sel(11 downto 6));

    p_tr : process(clk)
    begin
        if rising_edge(clk) then
            if s_tw_we = '1' then
                r_tr(to_integer(s_tw_a)) <= s_tw_r;
            end if;
            s_tr_q <= r_tr(to_integer(s_ct_ra));
        end if;
    end process;

    p_tg : process(clk)
    begin
        if rising_edge(clk) then
            if s_tw_we = '1' then
                r_tg(to_integer(s_tw_a)) <= s_tw_g;
            end if;
            s_tg_q <= r_tg(to_integer(s_ct_ra));
        end if;
    end process;

    p_tb : process(clk)
    begin
        if rising_edge(clk) then
            if s_tw_we = '1' then
                r_tb(to_integer(s_tw_a)) <= s_tw_b;
            end if;
            s_tb_q <= r_tb(to_integer(s_ct_ra));
        end if;
    end process;

    p_hr : process(clk)
    begin
        if rising_edge(clk) then
            s_hr_q <= C_HUE(to_integer(s_hr_a));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The source's tone as a shade factor for the present figure (32 = unchanged)
    ---------------------------------------------------------------------------
    p_shd : process(clk)
        variable v_d : unsigned(9 downto 0);
        variable v_e : unsigned(10 downto 0);
        variable v_s : unsigned(5 downto 0);
    begin
        if rising_edge(clk) then
            if s2_l < 64 then
                v_d := (others => '0');
            else
                v_d := s2_l - 64;
            end if;
            v_e := ('0' & v_d) + ("00" & v_d(9 downto 1));       -- (half as bright again: mid tones stay light)
            if v_e(10) = '1' then
                h_v <= (others => '1');
            else
                h_v <= v_e(9 downto 5);
            end if;
            h_p <= q_kv * (not h_v);
            v_s := to_unsigned(32, 6) - resize(h_p(10 downto 6), 6);
            if q_white = '1' then
                v_s := to_unsigned(12, 6) + ('0' & v_s(5 downto 1)) + ("000" & v_s(5 downto 3));
            end if;
            h_sh(0) <= v_s;
            for i in 1 to C_SHD loop
                h_sh(i) <= h_sh(i - 1);
            end loop;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Colour: the set of moments over the cell (or, stacked, only the newest)
    -- -> two table sums, each channel stopping at white (1023) -> ground -> the
    -- camera's shade (two partial products, then their sum) -> luma
    -- (5 R + 9 G + 2 B) / 16 and colour differences -> output range
    ---------------------------------------------------------------------------
    p_col : process(clk)
        variable v_low : std_logic_vector(11 downto 0);
        variable v_r, v_g, v_b : unsigned(9 downto 0);
        variable v_r5, v_g5, v_b5 : unsigned(9 downto 0);
        variable v_y   : unsigned(14 downto 0);
        variable v_db  : signed(10 downto 0);
        variable v_y5  : unsigned(12 downto 0);
        variable v_d5  : signed(13 downto 0);
        variable v_cb, v_cr : std_logic_vector(9 downto 0);
    begin
        if rising_edge(clk) then
            if d_ph = '0' then
                v_low := d_acc and std_logic_vector(unsigned(not d_acc) + 1);
                if q_stack = '1' then
                    x_sel <= v_low;
                else
                    x_sel <= d_acc;
                end if;
                x_now0 <= d_acc(0);
                if d_acc = "000000000000" then
                    x_any0 <= '0';
                else
                    x_any0 <= '1';
                end if;
                x_lr   <= unsigned(s_tr_q(9 downto 0));
                x_lg   <= unsigned(s_tg_q(9 downto 0));
                x_lb   <= unsigned(s_tb_q(9 downto 0));
                x_now1 <= x_now0;
                x_any1 <= x_any0;
            else
                x_rs   <= ('0' & x_lr) + ('0' & unsigned(s_tr_q(9 downto 0)));
                x_gs   <= ('0' & x_lg) + ('0' & unsigned(s_tg_q(9 downto 0)));
                x_bs   <= ('0' & x_lb) + ('0' & unsigned(s_tb_q(9 downto 0)));
                x_now2 <= x_now1;
                x_any2 <= x_any1;
            end if;

            -- the shade is for the present figure only
            if x_now1 = '1' then
                x_shg <= h_sh(C_SHD);
            else
                x_shg <= to_unsigned(32, 6);
            end if;

            -- each channel stops at white; the ground; the present drawn solid
            if x_rs(10) = '1' then v_r := (others => '1'); else v_r := x_rs(9 downto 0); end if;
            if x_gs(10) = '1' then v_g := (others => '1'); else v_g := x_gs(9 downto 0); end if;
            if x_bs(10) = '1' then v_b := (others => '1'); else v_b := x_bs(9 downto 0); end if;
            if q_white = '1' then
                if q_stack = '0' then
                    v_r := not v_r;                           -- films: what they leave of the white
                    v_g := not v_g;
                    v_b := not v_b;
                elsif x_any2 = '0' then
                    v_r := (others => '1');
                    v_g := (others => '1');
                    v_b := (others => '1');
                end if;
            end if;
            if q_solid = '1' and x_now2 = '1' then
                if q_white = '1' then
                    v_r := (others => '0');
                    v_g := (others => '0');
                    v_b := (others => '0');
                else
                    v_r := (others => '1');
                    v_g := (others => '1');
                    v_b := (others => '1');
                end if;
            end if;
            x_ra <= v_r * x_shg(2 downto 0);
            x_rb <= v_r * x_shg(5 downto 3);
            x_ga <= v_g * x_shg(2 downto 0);
            x_gb <= v_g * x_shg(5 downto 3);
            x_ba <= v_b * x_shg(2 downto 0);
            x_bb <= v_b * x_shg(5 downto 3);

            x_r4 <= resize(x_ra, 16) + shift_left(resize(x_rb, 16), 3);
            x_g4 <= resize(x_ga, 16) + shift_left(resize(x_gb, 16), 3);
            x_b4 <= resize(x_ba, 16) + shift_left(resize(x_bb, 16), 3);

            -- luma = (5 R + 9 G + 2 B) / 16, in two steps
            v_r5 := x_r4(14 downto 5);
            v_g5 := x_g4(14 downto 5);
            v_b5 := x_b4(14 downto 5);
            x_y5 <= shift_left(resize(v_r5, 13), 2) + resize(v_r5, 13);
            x_y9 <= shift_left(resize(v_g5, 14), 3) + resize(v_g5, 14);
            x_b5 <= v_b5;

            v_y  := resize(x_y5, 15) + resize(x_y9, 15) + shift_left(resize(x_b5, 15), 1);
            x_y6 <= v_y(13 downto 4);
            x_r6 <= x_y5;                                     -- five times the red
            x_b6 <= x_b5;

            -- colour differences (half of blue - luma, five eighths of red - luma) about 512;
            -- luma eased toward black (white 769)
            v_db := signed(resize(x_b6, 11)) - signed(resize(x_y6, 11));
            v_y5 := shift_left(resize(x_y6, 13), 2) + resize(x_y6, 13);
            v_d5 := signed(resize(x_r6, 14)) - signed(resize(v_y5, 14));
            v_cb := (not v_db(10)) & std_logic_vector(v_db(9 downto 1));
            v_cr := (not v_d5(12)) & std_logic_vector(v_d5(11 downto 3));
            s_qy <= to_unsigned(64, 10) + x_y6 - resize(x_y6(9 downto 2), 10) - resize(x_y6(9 downto 4), 10);
            s_qb <= unsigned(v_cb);
            s_qr <= unsigned(v_cr);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Once a field, in the blanking: the picture just taken is stamped and, if
    -- it is time, kept; the controls; the gap between moments; the level; the
    -- colour tables (the 64 sets of six moments in Gray-code order, so each
    -- entry is the one before plus or minus one moment's colour); the mask
    -- lines wiped. Then the engine is started on the new field.
    ---------------------------------------------------------------------------
    p_seq : process(clk)
        variable v_kd   : signed(10 downto 0);
        variable v_k3   : unsigned(13 downto 0);
        variable v_rem  : unsigned(5 downto 0);
        variable v_bit  : unsigned(2 downto 0);
        variable v_gray : std_logic_vector(5 downto 0);
        variable v_hm   : unsigned(7 downto 0);
        variable v_val  : unsigned(9 downto 0);
        variable v_g    : signed(13 downto 0);
        variable v_dep  : unsigned(7 downto 0);
        variable v_e    : signed(11 downto 0);
        variable v_tw   : unsigned(8 downto 0);
        variable v_m19  : unsigned(18 downto 0);
        variable v_sp   : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            s_tw_we <= '0';
            f_q     <= s_hr_q;
            if q_clr = '1' then
                q_cc <= q_cc + 1;
                if q_cc = 1023 then
                    q_clr <= '0';
                end if;
            end if;

            -- The colour-table fill's own pipeline, always running. Which moment changes between
            -- this entry and the last, whether it joins or leaves the set, its hue ...
            if f_i(0) = '1' then v_bit := "000";
            elsif f_i(1) = '1' then v_bit := "001";
            elsif f_i(2) = '1' then v_bit := "010";
            elsif f_i(3) = '1' then v_bit := "011";
            elsif f_i(4) = '1' then v_bit := "100";
            else v_bit := "101";
            end if;
            v_gray := std_logic_vector(f_i xor ('0' & f_i(5 downto 1)));
            if f_h = '1' then
                f_m <= resize(v_bit, 4) + 6;
            else
                f_m <= resize(v_bit, 4);
            end if;
            f_sg <= v_gray(to_integer(v_bit));
            v_hm := (others => '0');
            if f_m(0) = '1' then v_hm := v_hm + q_hst; end if;
            if f_m(1) = '1' then v_hm := v_hm + shift_left(q_hst, 1); end if;
            if f_m(2) = '1' then v_hm := v_hm + shift_left(q_hst, 2); end if;
            if f_m(3) = '1' then v_hm := v_hm + shift_left(q_hst, 3); end if;
            f_hm  <= v_hm;
            f_hue <= q_hue0 + f_hm(7 downto 2);
            -- ... and its value in one channel (from the hue memory): one moment alone is white (black
            -- on the white ground); a film takes away 27/32 of what is not its colour; the gain
            if q_one = '1' then
                v_val := (others => not q_white);
            else
                v_val := unsigned(f_q(9 downto 0));
            end if;
            if q_film = '1' then
                v_val := not v_val;
            end if;
            f_va <= v_val;
            if q_film = '1' then
                f_vb <= f_va - resize(f_va(9 downto 3), 10) - resize(f_va(9 downto 5), 10);
            else
                f_vb <= f_va;
            end if;
            v_val := f_vb;
            case q_gn is
                when "00"   => null;
                when "01"   => v_val := v_val - resize(v_val(9 downto 3), 10);
                when others => v_val := v_val - resize(v_val(9 downto 2), 10);
            end case;
            if f_m >= q_n or f_i = 0 then
                v_val := (others => '0');
            end if;
            f_vc <= v_val;
            if f_sg = '1' then
                v_g := signed(resize(f_vc, 14));
            else
                v_g := -signed(resize(f_vc, 14));
            end if;

            case to_integer(q_s) is
                when 0 =>
                    if s_vb = '1' then
                        q_s   <= to_unsigned(1, 4);
                        q_clr <= '1';
                        q_cc  <= (others => '0');
                        o_pt  <= o_pt + 1;
                    end if;

                when 1 =>
                    if c_done = '1' then
                        q_s <= to_unsigned(2, 4);
                    end if;

                when 2 =>
                    -- the picture just taken is the newest; every few fields it is kept and the oldest is given up
                    t_stamp(to_integer(t_w)) <= t_frame;
                    t_ok(to_integer(t_w))    <= '1';
                    t_start <= t_w;
                    if q_hold = '0' then
                        t_frame <= t_frame + 1;
                        if t_c >= t_i then
                            t_c <= (others => '0');
                            t_w <= f_inc6(t_w);
                        else
                            t_c <= t_c + 1;
                        end if;
                    end if;
                    q_hk <= (others => '0');
                    q_kp <= '0';
                    q_s  <= to_unsigned(3, 4);

                when 3 =>
                    -- the knobs, two clocks each: each follows once four counts away, at either end of its
                    -- travel, or (in the first fields after loading) at once
                    if q_kp = '0' then
                        q_kr <= unsigned(registers_in(to_integer(q_hk)));
                        q_ko <= q_hv(to_integer(q_hk));
                        q_kp <= '1';
                    else
                        q_kp <= '0';
                        v_kd := signed(resize(q_kr, 11)) - signed(resize(q_ko, 11));
                        if q_hk /= 6 and (s_kv /= 15 or q_kr = 0 or q_kr = 1023
                           or (v_kd(10 downto 2) /= "000000000" and v_kd(10 downto 2) /= "111111111")) then
                            q_hv(to_integer(q_hk)) <= q_kr;
                            if q_hk = 2 then
                                -- Moments: twelve steps; in the first fields a value below twelve is the label's number
                                v_k3 := shift_left(resize(q_kr, 14), 3) + shift_left(resize(q_kr, 14), 2);
                                if s_kv /= 15 and q_kr < 12 then
                                    q_nm1 <= q_kr(3 downto 0);
                                else
                                    q_nm1 <= v_k3(13 downto 10);
                                end if;
                            end if;
                        end if;
                        q_hk <= q_hk + 1;
                        if q_hk = 7 then
                            q_s <= to_unsigned(4, 4);
                        end if;
                    end if;

                when 4 =>
                    if s_kv /= 15 then
                        s_kv <= s_kv + 1;
                    end if;
                    q_lvl  <= q_hv(0)(9 downto 2);
                    q_hue0 <= q_hv(1)(9 downto 4);
                    q_n    <= q_nm1 + 1;
                    if q_nm1 = 0 then
                        q_one <= '1';
                    else
                        q_one <= '0';
                    end if;
                    -- Twist: nothing within 16 of the middle, then up to 31 frames either way (half on the slow rasters)
                    q_twn <= not q_hv(3)(9);
                    if q_hv(3)(9) = '1' then
                        v_tw := q_hv(3)(8 downto 0);
                    else
                        v_tw := not q_hv(3)(8 downto 0);
                    end if;
                    if v_tw < 16 then
                        v_tw := (others => '0');
                    else
                        v_tw := v_tw - 16;
                    end if;
                    if s_slow = '1' then
                        v_tw := '0' & v_tw(8 downto 1);
                    end if;
                    q_twa   <= v_tw;
                    q_turn  <= q_hv(4)(9 downto 2);
                    q_kv    <= q_hv(5)(9 downto 4);
                    q_white <= registers_in(6)(0);
                    q_stack <= registers_in(6)(1);
                    q_hold  <= registers_in(6)(2);
                    q_solid <= registers_in(6)(3);
                    s_osc   <= registers_in(6)(4);
                    q_film  <= registers_in(6)(0) and not registers_in(6)(1);
                    -- the tone range: taken whole the first time, eased after
                    if r_max >= r_min then
                        if s_kv = 0 then
                            q_lo <= r_min;
                            q_hi <= r_max;
                        else
                            v_e  := signed(resize(r_min, 12)) - signed(resize(q_lo, 12));
                            v_e  := signed(resize(q_lo, 12)) + shift_right(v_e, 2);
                            q_lo <= unsigned(v_e(9 downto 0));
                            v_e  := signed(resize(r_max, 12)) - signed(resize(q_hi, 12));
                            v_e  := signed(resize(q_hi, 12)) + shift_right(v_e, 2);
                            q_hi <= unsigned(v_e(9 downto 0));
                        end if;
                    end if;
                    -- Span is the slider squared
                    q_mr  <= q_hv(7);
                    q_ml  <= q_hv(7)(9 downto 2);
                    q_ma  <= (others => '0');
                    q_k   <= (others => '0');
                    q_ret <= to_unsigned(12, 4);
                    q_s   <= to_unsigned(8, 4);

                when 12 =>
                    -- 72 frames at the top of the slider (36 on the slow rasters), in sixteenths
                    v_m19 := ('0' & q_ma) + resize(q_ma(17 downto 3), 19);
                    v_sp  := v_m19(18 downto 8);
                    if s_slow = '1' then
                        v_sp := '0' & v_sp(10 downto 1);
                    end if;
                    q_span <= v_sp;
                    -- the gap between moments: span / (moments - 1)
                    q_num <= '0' & v_sp;
                    if q_nm1 = 0 then
                        q_den <= to_unsigned(1, 4);
                    else
                        q_den <= q_nm1;
                    end if;
                    q_k   <= (others => '0');
                    q_rem <= (others => '0');
                    q_ret <= to_unsigned(6, 4);
                    q_s   <= to_unsigned(5, 4);

                when 5 =>
                    -- twelve-step division
                    v_rem := q_rem & q_num(11);
                    q_num <= q_num(10 downto 0) & '0';
                    if v_rem >= resize(q_den, 6) then
                        v_rem := v_rem - resize(q_den, 6);
                        q_quo <= q_quo(10 downto 0) & '1';
                    else
                        q_quo <= q_quo(10 downto 0) & '0';
                    end if;
                    q_rem <= v_rem(4 downto 0);
                    q_k   <= q_k + 1;
                    if q_k = 11 then
                        q_s <= q_ret;
                    end if;

                when 6 =>
                    q_dl <= q_quo(10 downto 0);
                    -- the hue step between moments: turn / moments
                    q_num <= "0000" & q_turn;
                    q_den <= q_n;
                    q_k   <= (others => '0');
                    q_rem <= (others => '0');
                    q_ret <= to_unsigned(7, 4);
                    q_s   <= to_unsigned(5, 4);

                when 7 =>
                    q_hst <= q_quo(7 downto 0);
                    -- the level, inside the tone range
                    if q_hi > q_lo then
                        q_mr <= q_hi - q_lo;
                    else
                        q_mr <= (others => '0');
                    end if;
                    q_ma  <= (others => '0');
                    q_ml  <= q_lvl;
                    q_k   <= (others => '0');
                    q_ret <= to_unsigned(9, 4);
                    q_s   <= to_unsigned(8, 4);

                when 8 =>
                    -- eight-step product q_mr x q_ml
                    if q_ml(7) = '1' then
                        q_ma <= (q_ma(16 downto 0) & '0') + resize(q_mr, 18);
                    else
                        q_ma <= q_ma(16 downto 0) & '0';
                    end if;
                    q_ml <= q_ml(6 downto 0) & '0';
                    q_k  <= q_k + 1;
                    if q_k = 7 then
                        q_s <= q_ret;
                    end if;

                when 9 =>
                    q_th <= q_lo + q_ma(17 downto 8);
                    -- Twist: frames across the picture height (the top's age when the top is the older end),
                    -- stepped once a stored row by an amount that spans the same time on every raster
                    if q_twn = '1' then
                        q_t0 <= "00" & q_twa & "0000";
                    else
                        q_t0 <= (others => '0');
                    end if;
                    q_mr  <= '0' & q_twa;
                    q_ml  <= s_tk & "000";
                    q_ma  <= (others => '0');
                    q_k   <= (others => '0');
                    q_ret <= to_unsigned(13, 4);
                    q_s   <= to_unsigned(8, 4);

                when 13 =>
                    q_ti <= q_ma(16 downto 10);
                    -- how often a picture is kept: the six must reach back as far as the oldest moment,
                    -- and no picture may grow older than the frame count can tell
                    v_dep := ('0' & q_span(10 downto 4)) + resize(q_twa(8 downto 4), 8);
                    if v_dep >= 100 then
                        t_i <= to_unsigned(24, 5);
                    else
                        t_i <= v_dep(6 downto 2);
                    end if;
                    -- light adds up where moments overlap: past six each gives a little less
                    if q_stack = '1' or q_white = '1' or q_n < 7 then
                        q_gn <= "00";
                    elsif q_n < 9 then
                        q_gn <= "01";
                    else
                        q_gn <= "10";
                    end if;
                    f_h  <= '0';
                    f_i  <= (others => '0');
                    f_ph <= (others => '0');
                    f_ar <= (others => '0');
                    f_ag <= (others => '0');
                    f_ab <= (others => '0');
                    q_s  <= to_unsigned(10, 4);

                when 10 =>
                    -- a table entry: three clocks for the moment and its hue to settle, the hue memory's
                    -- three channels, three sums, the write
                    f_ph <= f_ph + 1;
                    case to_integer(f_ph) is
                        when 3 =>
                            s_hr_a <= "00" & f_hue;
                        when 4 =>
                            s_hr_a <= "01" & f_hue;
                        when 5 =>
                            s_hr_a <= "10" & f_hue;
                        when 9 =>
                            f_ar <= f_ar + v_g;
                        when 10 =>
                            f_ag <= f_ag + v_g;
                        when 11 =>
                            f_ab <= f_ab + v_g;
                        when 12 =>
                            s_tw_we <= '1';
                            s_tw_a  <= unsigned(f_h & v_gray);
                            if f_ar > 1023 then
                                s_tw_r <= x"03FF";
                            else
                                s_tw_r <= std_logic_vector(resize(f_ar, 16));
                            end if;
                            if f_ag > 1023 then
                                s_tw_g <= x"03FF";
                            else
                                s_tw_g <= std_logic_vector(resize(f_ag, 16));
                            end if;
                            if f_ab > 1023 then
                                s_tw_b <= x"03FF";
                            else
                                s_tw_b <= std_logic_vector(resize(f_ab, 16));
                            end if;
                        when 13 =>
                            f_ph <= (others => '0');
                            if f_i = 63 then
                                f_i  <= (others => '0');
                                f_ar <= (others => '0');
                                f_ag <= (others => '0');
                                f_ab <= (others => '0');
                                if f_h = '1' then
                                    q_s <= to_unsigned(11, 4);
                                else
                                    f_h <= '1';
                                end if;
                            else
                                f_i <= f_i + 1;
                            end if;
                        when others =>
                            null;
                    end case;

                when 11 =>
                    if q_clr = '0' then
                        q_fsr <= not q_fsr;
                        q_s   <= to_unsigned(0, 4);
                    end if;

                when others =>
                    q_s <= to_unsigned(0, 4);
            end case;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The program's own active window: starts 3 or 4 clocks after the
    -- source's, whichever keeps its place against hsync at the usual parity;
    -- ends on its own pixel count.
    ---------------------------------------------------------------------------
    p_gav : process(clk)
    begin
        if rising_edge(clk) then
            a_hsq <= data_in.hsync_n;
            a_hsr <= a_hsq and not data_in.hsync_n;
            a_avq <= data_in.avid;
            a_avr <= data_in.avid and not a_avq;
            if a_hsr = '1' then
                a_ph  <= '0';
                a_arm <= '1';
            else
                a_ph <= not a_ph;
            end if;
            a_rsr <= a_rsr(1 downto 0) & '0';
            if a_avr = '1' and a_arm = '1' then
                a_arm    <= '0';
                a_rsr(0) <= '1';
                a_sel    <= a_ph xor a_par;
                if a_ph = '1' then
                    if a_pc /= 15 then a_pc <= a_pc + 1; end if;
                else
                    if a_pc /= 0 then a_pc <= a_pc - 1; end if;
                end if;
            end if;
            if a_pc = 15 then
                a_par <= '1';
            elsif a_pc = 0 then
                a_par <= '0';
            end if;
            if (a_sel = '0' and a_rsr(1) = '1') or (a_sel = '1' and a_rsr(2) = '1') then
                a_avid <= '1';
                a_cnt  <= (others => '0');
            elsif a_avid = '1' then
                a_cnt <= a_cnt + 1;
                if a_cnt = a_wm1 or a_hsr = '1' then
                    a_avid <= '0';
                end if;
            end if;
            if s_vb = '1' and s_wl /= 0 then
                a_wm1 <= s_wl - 1;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Output: syncs and the window through a delay chain; [1 2 1] across on all
    -- three channels, neutral outside the window (those registers are the outputs)
    ---------------------------------------------------------------------------
    p_out : process(clk)
    begin
        if rising_edge(clk) then
            s_ch(0) <= a_avid & s1_fn & s1_vs & s1_hs;
            for i in 1 to 11 loop
                s_ch(i) <= s_ch(i - 1);
            end loop;
            s_gv45 <= s_ch(11)(3);
            s_gv46 <= s_gv45;
            s_gv47 <= s_gv46;
            s_syd(1) <= s_ch(11)(2 downto 0);
            for i in 2 to 6 loop
                s_syd(i) <= s_syd(i - 1);
            end loop;

            s_qy1 <= s_qy; s_qy2 <= s_qy1;
            s_qb1 <= s_qb; s_qb2 <= s_qb1;
            s_qr1 <= s_qr; s_qr2 <= s_qr1;
            if s_gv47 = '1' then
                s_fy <= resize(shift_right(resize(s_qy2, 12) + resize(s_qy1 & '0', 12) + resize(s_qy, 12) + 2, 2), 10);
                s_fb <= resize(shift_right(resize(s_qb2, 12) + resize(s_qb1 & '0', 12) + resize(s_qb, 12) + 2, 2), 10);
                s_fr <= resize(shift_right(resize(s_qr2, 12) + resize(s_qr1 & '0', 12) + resize(s_qr, 12) + 2, 2), 10);
            else
                s_fy <= to_unsigned(64, 10);
                s_fb <= to_unsigned(512, 10);
                s_fr <= to_unsigned(512, 10);
            end if;
            s_oav <= s_gv47;
            s_osy <= s_syd(6);
        end if;
    end process;

    data_out.y       <= std_logic_vector(s_fy);
    data_out.u       <= std_logic_vector(s_fr);                -- the hardware's U is Cr
    data_out.v       <= std_logic_vector(s_fb);
    data_out.avid    <= s_oav;
    data_out.hsync_n <= s_osy(0);
    data_out.vsync_n <= s_osy(1);
    data_out.field_n <= s_osy(2);

end architecture;
