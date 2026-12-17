-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Carve
-- Author:              czartroniks
--
-- The screen gives its width to whatever has detail. Every line is stretched
-- where the picture is busy and squeezed where it is plain, so faces swell
-- and bare wall folds away: a funhouse mirror shaped by the picture itself.
--
-- Engine:
--   map      last field's detail in 80 x 24 cells: |difference of two 2-pixel
--            sums four pixels apart|, summed over the cell (a column-sum
--            memory), eased into a stored map (Lag)
--   tables   for each map row a small sequencer makes a table of 80 rates
--            (source pixels per screen pixel): the map row smoothed down
--            [1 2 1] and along (a one-pole filter run both ways, Reach);
--            D = mean + Carve x clip(e - Floor x mean, 0, 4 x mean) (+ a
--            travelling swell), or the same with the clip turned round
--            (Give = Plain); rate = mean(D) / D by a serial divider, so a
--            line always spans the whole picture
--   warp     two running source positions, one per neighbouring map row,
--            each stepping through its row's table cell by cell; the pixel's
--            source is a blend of the two by the line's place between rows
--   store    the line before, in two banks: luma as even and odd pixels (two
--            memories, so both neighbours of any position are read at once),
--            chroma at quarter width the same way; read with a 4-bit blend
--   output   Folds (shade by the squeeze), Rules (a grid carried with the
--            picture), Paint; [1 2 1] on Y, U and V, blanked outside a
--            generated avid (parity-locked start)
--
-- Latency: 20 clocks in every mode (and one line down). processing_delay_clks = 20.
--
-- Register map:
--   registers_in(0)    K1 Reach    how far a busy area spreads its claim
--   registers_in(1)    K2 Floor    detail below this share of the row's mean claims nothing
--   registers_in(2)    K3 Lag      how slowly the map follows the picture
--   registers_in(3)    K4 Swell    a bulge that travels across the screen
--   registers_in(4)    K5 Paint    natural / vivid / mono / sepia / ice / rose / negative / x-ray
--   registers_in(5)    K6 Video    camera strength
--   registers_in(6)(0) S7  Give    Detail / Plain
--   registers_in(6)(1) S8  Folds   Off / On
--   registers_in(6)(2) S9  Rules   Off / On
--   registers_in(6)(3) S10 Map     Live / Frozen
--   registers_in(6)(4) S11 Source  Video / Osc
--   registers_in(7)    P12 Carve   how much width the detail takes
--   registers_in(8)    timing ID (3 downto 0)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture carve of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 20;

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
    -- Memories
    ---------------------------------------------------------------------------
    type t_ry  is array (0 to 2047) of std_logic_vector(7 downto 0);
    type t_rc  is array (0 to 511) of std_logic_vector(15 downto 0);
    type t_r16 is array (0 to 255) of std_logic_vector(15 downto 0);

    signal r_ye, r_yo : t_ry := (others => (others => '0'));     -- luma, even / odd pixels: bank (1) & pixel / 2
    signal r_ce, r_co : t_rc := (others => x"8080");            -- U & V, even / odd quarter pixels (neutral until written)
    signal r_g  : t_ry := (others => (others => '0'));           -- the map: row x 80 + cell
    signal r_ca : t_r16 := (others => (others => '0'));          -- column sums of the detail
    signal r_x  : t_r16 := (others => (others => '0'));          -- the sequencer's row
    signal r_ta, r_tb : t_r16 := (others => (others => '0'));    -- rates of even / odd map rows: slot (1) & cell (7)

    signal s_yeq, s_yoq, s_gq : std_logic_vector(7 downto 0) := (others => '0');
    signal s_ceq, s_coq, s_caq, s_xq, s_taq, s_tbq : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_ye : signal is true;
    attribute no_rw_check of r_yo : signal is true;
    attribute no_rw_check of r_ce : signal is true;
    attribute no_rw_check of r_co : signal is true;
    attribute no_rw_check of r_g  : signal is true;
    attribute no_rw_check of r_ca : signal is true;
    attribute no_rw_check of r_x  : signal is true;
    attribute no_rw_check of r_ta : signal is true;
    attribute no_rw_check of r_tb : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid     : std_logic_vector(3 downto 0) := (others => '0');
    signal s_vstep_x : unsigned(2 downto 0) := "010";
    signal s_vstep_y : unsigned(11 downto 0) := (others => '0');
    signal s_wm1     : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_fstep   : unsigned(3 downto 0) := (others => '0');
    signal s_cwd     : unsigned(4 downto 0) := to_unsigned(24, 5);       -- pixels in a map cell
    signal s_rmax    : unsigned(13 downto 0) := to_unsigned(10752, 14);  -- top rate, 4.10 (0.44 of a cell)
    signal s_rh      : unsigned(5 downto 0) := to_unsigned(45, 6);       -- lines in a map row
    signal s_ainc    : unsigned(9 downto 0) := to_unsigned(182, 10);     -- 32 x 256 / lines in a row
    signal s_psh     : std_logic := '1';                                 -- the cell's line sum / 4 first
    signal s_esh     : unsigned(2 downto 0) := to_unsigned(4, 3);        -- then the column sum >> this
    signal s_two     : std_logic := '1';                                 -- level rules two lines tall

    ---------------------------------------------------------------------------
    -- Generated avid (parity-locked start, fixed-width end): aurora / cubist
    ---------------------------------------------------------------------------
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt  : unsigned(10 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Input side ("tN" = N clocks after data_in; g_avid is t4, s_av(i) is t(4 + i))
    ---------------------------------------------------------------------------
    signal s1_y, s1_u, s1_v, s2_y, s3_e : unsigned(9 downto 0) := (others => '0');
    signal s2_u, s2_v, s3_u, s3_v, s4_u, s4_v : unsigned(7 downto 0) := (others => '0');
    signal s4_l   : unsigned(8 downto 0) := (others => '0');
    signal s5_y, s5_u, s5_v, s6_y, s6_u, s6_v : unsigned(7 downto 0) := (others => '0');
    type t_sy is array (natural range <>) of std_logic_vector(2 downto 0);
    signal s_sy   : t_sy(1 to 19) := (others => (others => '0'));
    signal s_av   : std_logic_vector(15 downto 1) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';
    signal s_vx   : unsigned(12 downto 0) := (others => '0');
    signal s_vy   : unsigned(18 downto 0) := (others => '0');
    signal s_o1, s_o2 : unsigned(11 downto 0) := (others => '0');
    signal s_lpar : std_logic := '0';                                    -- the bank this line is written to

    ---------------------------------------------------------------------------
    -- Store writes and the detail map (pixel at t6)
    ---------------------------------------------------------------------------
    signal s_wx   : unsigned(10 downto 0) := (others => '0');
    signal s_yewe, s_yowe, s_cewe, s_cowe : std_logic := '0';
    signal s_ywa  : unsigned(10 downto 0) := (others => '0');
    signal s_ywd  : std_logic_vector(7 downto 0) := (others => '0');
    signal s_cwa  : unsigned(8 downto 0) := (others => '0');
    signal s_cwdt : std_logic_vector(15 downto 0) := (others => '0');
    type t_h6 is array (0 to 5) of unsigned(7 downto 0);
    signal s_yh   : t_h6 := (others => (others => '0'));
    signal s_dn   : unsigned(5 downto 0) := (others => '0');             -- the pixel's detail, 0 .. 63
    signal s_lead : unsigned(2 downto 0) := (others => '0');
    signal s_ex   : unsigned(4 downto 0) := (others => '0');             -- pixel in the cell
    signal s_ec   : unsigned(6 downto 0) := (others => '0');             -- cell
    signal s_cs   : unsigned(10 downto 0) := (others => '0');            -- the cell's sum along this line
    signal s_car  : unsigned(15 downto 0) := (others => '0');
    signal s_el   : unsigned(5 downto 0) := (others => '0');             -- line in the map row
    signal s_er   : unsigned(4 downto 0) := (others => '0');             -- map row
    signal s_eb   : unsigned(10 downto 0) := (others => '0');            -- row x 80
    signal s_ce1, s_ce2, s_ce3, s_ce4 : std_logic := '0';
    signal s_cc1  : unsigned(6 downto 0) := (others => '0');
    signal s_tot  : unsigned(15 downto 0) := (others => '0');
    signal s_en   : unsigned(7 downto 0) := (others => '0');
    signal s_gold : unsigned(7 downto 0) := (others => '0');
    signal s_gdf  : signed(8 downto 0) := (others => '0');
    signal s_gpr  : signed(13 downto 0) := (others => '0');
    signal s_cawe, s_gwe : std_logic := '0';
    signal s_cawa : unsigned(6 downto 0) := (others => '0');
    signal s_cawd : std_logic_vector(15 downto 0) := (others => '0');
    signal s_gwa, s_gra, s_ia : unsigned(10 downto 0) := (others => '0');
    signal s_gwd  : std_logic_vector(7 downto 0) := (others => '0');
    signal s_irq, s_irq1, s_irq2 : std_logic := '0';
    signal s_lfsr : unsigned(14 downto 0) := to_unsigned(1, 15);

    ---------------------------------------------------------------------------
    -- Rate tables: the sequencer
    ---------------------------------------------------------------------------
    attribute fsm_encoding : string;
    signal s_bs   : unsigned(5 downto 0) := (others => '0');
    attribute fsm_encoding of s_bs : signal is "none";
    signal s_bw   : unsigned(4 downto 0) := (others => '0');
    signal s_bgo, s_bbusy : std_logic := '0';
    signal s_brow : unsigned(4 downto 0) := (others => '0');
    signal s_bc   : unsigned(6 downto 0) := (others => '0');
    signal s_bam, s_ba0, s_bap, s_baddr : unsigned(10 downto 0) := (others => '0');
    signal s_gc   : unsigned(1 downto 0) := (others => '0');
    signal s_g0, s_g1, s_v : unsigned(7 downto 0) := (others => '0');
    signal s_fs   : unsigned(11 downto 0) := (others => '0');            -- the filter's state, 8.4
    signal s_ma   : signed(12 downto 0) := (others => '0');
    signal s_mb   : unsigned(5 downto 0) := (others => '0');
    signal s_mpl, s_mph : signed(15 downto 0) := (others => '0');
    signal s_mp   : signed(18 downto 0) := (others => '0');
    signal s_xra, s_xwa : unsigned(6 downto 0) := (others => '0');
    signal s_xwe  : std_logic := '0';
    signal s_xwd  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_xr   : unsigned(15 downto 0) := (others => '0');
    signal s_se   : unsigned(14 downto 0) := (others => '0');
    signal s_mean : unsigned(7 downto 0) := to_unsigned(1, 8);
    signal s_th   : unsigned(7 downto 0) := (others => '0');
    signal s_xb   : unsigned(11 downto 0) := (others => '0');
    signal s_ev   : signed(9 downto 0) := (others => '0');
    signal s_trw  : unsigned(3 downto 0) := (others => '0');
    signal s_sd   : unsigned(19 downto 0) := (others => '0');
    signal s_num  : unsigned(23 downto 0) := (others => '0');
    signal s_dv   : unsigned(13 downto 0) := (others => '0');
    signal s_drem : unsigned(14 downto 0) := (others => '0');
    signal s_dq   : unsigned(23 downto 0) := (others => '0');
    signal s_dsh  : unsigned(23 downto 0) := (others => '0');
    signal s_dn2  : unsigned(4 downto 0) := (others => '0');
    signal s_dov  : std_logic := '0';
    signal s_twe_a, s_twe_b : std_logic := '0';
    signal s_twa  : unsigned(7 downto 0) := (others => '0');
    signal s_twd  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_prow : unsigned(6 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Lines: which two map rows, and the blend between them
    ---------------------------------------------------------------------------
    signal s_yl   : signed(6 downto 0) := (others => '0');               -- line from the upper row's middle
    signal s_b    : unsigned(4 downto 0) := (others => '0');             -- upper row (0 .. 22)
    signal s_aacc : unsigned(13 downto 0) := (others => '0');
    signal s_w    : unsigned(5 downto 0) := (others => '0');             -- weight of the odd row's position, 0 .. 32
    signal s_sla, s_slb : std_logic := '0';
    signal s_lrow, s_lrow1, s_lgo : std_logic := '0';
    signal s_lreq : unsigned(4 downto 0) := (others => '0');
    signal s_hrule, s_hr1, s_hr2 : std_logic := '0';
    signal s_vyq  : std_logic := '0';

    ---------------------------------------------------------------------------
    -- The two running positions (pixel at t5)
    ---------------------------------------------------------------------------
    signal s_di   : unsigned(2 downto 0) := (others => '0');
    signal s_sa, s_sb : unsigned(20 downto 0) := (others => '0');        -- source position, 11.10
    signal s_ra, s_rb : signed(15 downto 0) := (others => '0');          -- left in the cell, 5.10
    signal s_rca, s_rna, s_rcb, s_rnb : unsigned(13 downto 0) := (others => '0');
    signal s_tra, s_trb : unsigned(7 downto 0) := (others => '0');
    signal s_cma, s_cmb, s_cmna, s_cmnb : signed(15 downto 0) := (others => '0');
    signal s_adva, s_advb : std_logic := '0';

    ---------------------------------------------------------------------------
    -- Read and draw
    ---------------------------------------------------------------------------
    signal s6_d   : signed(15 downto 0) := (others => '0');
    signal s6_a, s7_a : unsigned(14 downto 0) := (others => '0');
    signal s7_pl, s7_ph : signed(18 downto 0) := (others => '0');
    signal s8_i   : unsigned(10 downto 0) := (others => '0');
    signal s8_f   : unsigned(3 downto 0) := (others => '0');
    signal s_yea, s_yoa : unsigned(10 downto 0) := (others => '0');
    signal s_cea, s_coa : unsigned(8 downto 0) := (others => '0');
    signal s9_par, s10_par, s9_cpar, s10_cpar : std_logic := '0';
    signal s9_f, s10_f, s11_f, s9_cf, s10_cf, s11_cf : unsigned(3 downto 0) := (others => '0');
    signal s9_rb, s9_rule, s9_rule2 : std_logic := '0';
    signal s_ruled : std_logic_vector(16 downto 10) := (others => '0');
    signal s11_ya, s11_yb, s11_ua, s11_ub, s11_va, s11_vb : unsigned(7 downto 0) := (others => '0');
    signal s12_ya, s12_ua, s12_va, s13_ya, s13_ua, s13_va : unsigned(7 downto 0) := (others => '0');
    signal s12_dy, s12_du, s12_dv : signed(8 downto 0) := (others => '0');
    signal s12_f, s12_cf : unsigned(3 downto 0) := (others => '0');
    signal s13_py, s13_pu, s13_pv : signed(12 downto 0) := (others => '0');
    signal s14_y, s14_u, s14_v : unsigned(7 downto 0) := (others => '0');
    signal s_fgt  : unsigned(7 downto 0) := to_unsigned(128, 8);
    signal s_fg   : unsigned(10 downto 0) := to_unsigned(1024, 11);      -- the fold gain, eased along the line, 8.3
    signal s15_ll, s15_lh : signed(12 downto 0) := (others => '0');
    signal s15_pu, s15_pv : signed(14 downto 0) := (others => '0');
    signal s16_l  : unsigned(7 downto 0) := (others => '0');
    signal s16_cu, s16_cv : signed(10 downto 0) := (others => '0');
    signal s17_y, s17_u, s17_v, s18_y, s18_u, s18_v : unsigned(9 downto 0) := (others => '0');
    signal s19_y, s19_u, s19_v, s19_py, s19_pu, s19_pv : unsigned(9 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Controls and the field sequencer
    ---------------------------------------------------------------------------
    signal s_nf   : unsigned(3 downto 0) := (others => '0');
    signal s_h1, s_h2, s_h3, s_h4, s_h5, s_h6, s_h12 : unsigned(9 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_st   : unsigned(3 downto 0) := (others => '0');
    signal s_frst, s_lz : std_logic := '0';
    signal s_beta : unsigned(4 downto 0) := to_unsigned(6, 5);
    signal s_fl   : unsigned(3 downto 0) := to_unsigned(6, 4);
    signal s_alpha : unsigned(4 downto 0) := to_unsigned(16, 5);
    signal s_amp  : unsigned(3 downto 0) := (others => '0');
    signal s_k    : unsigned(5 downto 0) := (others => '0');
    signal s_zi   : unsigned(2 downto 0) := (others => '0');
    signal s_vk   : unsigned(4 downto 0) := (others => '1');
    signal s_vfull : std_logic := '1';
    signal s_php  : unsigned(14 downto 0) := (others => '0');            -- the swell's place, 7.8
    signal s_cgm  : unsigned(5 downto 0) := to_unsigned(32, 6);
    signal s_cgn  : std_logic := '0';
    signal s_pend : std_logic := '0';
    signal s_prq  : unsigned(4 downto 0) := (others => '0');
    signal s_tu, s_tv : signed(8 downto 0) := (others => '0');
    signal s_inv  : std_logic := '0';
    signal s_fcq2 : unsigned(11 downto 0) := (others => '0');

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
                    s_cwd <= to_unsigned(9, 5);  s_rmax <= to_unsigned(4032, 14);
                when 5 | 6 | 14 =>
                    s_vstep_x <= "011"; s_wm1 <= to_unsigned(1279, 11);
                    s_cwd <= to_unsigned(16, 5); s_rmax <= to_unsigned(7168, 14);
                when others =>
                    s_vstep_x <= "010"; s_wm1 <= to_unsigned(1919, 11);
                    s_cwd <= to_unsigned(24, 5); s_rmax <= to_unsigned(10752, 14);
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0          => s_rh <= to_unsigned(10, 6); s_ainc <= to_unsigned(819, 10); s_psh <= '0'; s_esh <= to_unsigned(2, 3);   -- 480i
                when 4          => s_rh <= to_unsigned(20, 6); s_ainc <= to_unsigned(410, 10); s_psh <= '0'; s_esh <= to_unsigned(3, 3);   -- 480p
                when 8          => s_rh <= to_unsigned(12, 6); s_ainc <= to_unsigned(683, 10); s_psh <= '0'; s_esh <= to_unsigned(3, 3);   -- 576i
                when 12         => s_rh <= to_unsigned(24, 6); s_ainc <= to_unsigned(341, 10); s_psh <= '0'; s_esh <= to_unsigned(4, 3);   -- 576p
                when 5 | 6 | 14 => s_rh <= to_unsigned(30, 6); s_ainc <= to_unsigned(273, 10); s_psh <= '0'; s_esh <= to_unsigned(5, 3);   -- 720p
                when 1 | 2 | 10 => s_rh <= to_unsigned(22, 6); s_ainc <= to_unsigned(372, 10); s_psh <= '1'; s_esh <= to_unsigned(3, 3);   -- 1080i
                when others     => s_rh <= to_unsigned(45, 6); s_ainc <= to_unsigned(182, 10); s_psh <= '1'; s_esh <= to_unsigned(4, 3);   -- 1080p
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 4 | 8 | 12 | 1 | 2 | 10 => s_two <= '0';
                when others                      => s_two <= '1';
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
    -- Input side: latch, field detect, 8-bit luma and chroma (or the Osc source), camera strength
    ---------------------------------------------------------------------------
    p_in : process(clk)
        variable v_go : std_logic;
        variable v_xp, v_yi, v_u1, v_u2 : unsigned(11 downto 0);
        variable v_t1, v_t4, v_t5 : unsigned(7 downto 0);
        variable v_t2 : unsigned(6 downto 0);
        variable v_dd : signed(8 downto 0);
        variable v_pd : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            -- t1: input latch (U/V swapped here and again at the output)
            s1_y  <= unsigned(data_in.y);
            s1_u  <= unsigned(data_in.v);
            s1_v  <= unsigned(data_in.u);
            s_sy(1) <= data_in.field_n & data_in.vsync_n & data_in.hsync_n;
            for i in 2 to 19 loop
                s_sy(i) <= s_sy(i - 1);
            end loop;
            s_av <= s_av(14 downto 1) & g_avid;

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

            -- virtual coordinates (1080-line units; x in half units), one clock ahead of g_avid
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
            s_o1 <= v_yi + resize(s_fcq2(11 downto 2), 12);
            s_o2 <= v_yi - resize(s_fcq2(11 downto 1), 12);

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

            -- t6: camera strength about mid grey
            if s_vfull = '1' then
                s6_y <= s5_y; s6_u <= s5_u; s6_v <= s5_v;
            else
                v_dd := signed('0' & s5_y) - 128;
                v_pd := f_mul(v_dd, s_vk);
                v_dd := to_signed(128, 9) + resize(shift_right(v_pd, 5), 9);
                s6_y <= unsigned(v_dd(7 downto 0));
                v_dd := signed('0' & s5_u) - 128;
                v_pd := f_mul(v_dd, s_vk);
                v_dd := to_signed(128, 9) + resize(shift_right(v_pd, 5), 9);
                s6_u <= unsigned(v_dd(7 downto 0));
                v_dd := signed('0' & s5_v) - 128;
                v_pd := f_mul(v_dd, s_vk);
                v_dd := to_signed(128, 9) + resize(shift_right(v_pd, 5), 9);
                s6_v <= unsigned(v_dd(7 downto 0));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    p_rye : process(clk)
    begin
        if rising_edge(clk) then
            if s_yewe = '1' then
                r_ye(to_integer(s_ywa)) <= s_ywd;
            end if;
            s_yeq <= r_ye(to_integer(s_yea));
        end if;
    end process;

    p_ryo : process(clk)
    begin
        if rising_edge(clk) then
            if s_yowe = '1' then
                r_yo(to_integer(s_ywa)) <= s_ywd;
            end if;
            s_yoq <= r_yo(to_integer(s_yoa));
        end if;
    end process;

    p_rce : process(clk)
    begin
        if rising_edge(clk) then
            if s_cewe = '1' then
                r_ce(to_integer(s_cwa)) <= s_cwdt;
            end if;
            s_ceq <= r_ce(to_integer(s_cea));
        end if;
    end process;

    p_rco : process(clk)
    begin
        if rising_edge(clk) then
            if s_cowe = '1' then
                r_co(to_integer(s_cwa)) <= s_cwdt;
            end if;
            s_coq <= r_co(to_integer(s_coa));
        end if;
    end process;

    p_rg : process(clk)
    begin
        if rising_edge(clk) then
            if s_gwe = '1' then
                r_g(to_integer(s_gwa)) <= s_gwd;
            end if;
            s_gq <= r_g(to_integer(s_gra));
        end if;
    end process;

    p_rca : process(clk)
    begin
        if rising_edge(clk) then
            if s_cawe = '1' then
                r_ca(to_integer(s_cawa)) <= s_cawd;
            end if;
            s_caq <= r_ca(to_integer(s_ec));
        end if;
    end process;

    p_rx : process(clk)
    begin
        if rising_edge(clk) then
            if s_xwe = '1' then
                r_x(to_integer(s_xwa)) <= s_xwd;
            end if;
            s_xq <= r_x(to_integer(s_xra));
        end if;
    end process;

    p_rta : process(clk)
    begin
        if rising_edge(clk) then
            if s_twe_a = '1' then
                r_ta(to_integer(s_twa)) <= s_twd;
            end if;
            s_taq <= r_ta(to_integer(s_tra));
        end if;
    end process;

    p_rtb : process(clk)
    begin
        if rising_edge(clk) then
            if s_twe_b = '1' then
                r_tb(to_integer(s_twa)) <= s_twd;
            end if;
            s_tbq <= r_tb(to_integer(s_trb));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Store writes; the detail map
    ---------------------------------------------------------------------------
    p_map : process(clk)
        variable v_ls6, v_le6 : std_logic;
        variable v_s0, v_s1 : unsigned(8 downto 0);
        variable v_df : signed(9 downto 0);
        variable v_ab : unsigned(9 downto 0);
        variable v_cs : unsigned(10 downto 0);
        variable v_add : unsigned(10 downto 0);
        variable v_t  : unsigned(15 downto 0);
        variable v_e  : unsigned(15 downto 0);
        variable v_g  : signed(13 downto 0);
        variable v_n  : signed(9 downto 0);
    begin
        if rising_edge(clk) then
            v_ls6 := s_av(1) and not s_av(2);      -- the line's first pixel is at t6 on the next clock
            v_le6 := s_av(8) and not s_av(7);      -- after the line's last cell has been dealt with

            s_lfsr <= s_lfsr(13 downto 0) & (s_lfsr(14) xor s_lfsr(13));

            -- the store: this line into bank s_lpar (luma by pixel parity, chroma every fourth pixel)
            s_yewe <= '0'; s_yowe <= '0'; s_cewe <= '0'; s_cowe <= '0';
            if v_ls6 = '1' then
                s_wx <= (others => '0');
            elsif s_av(2) = '1' then
                s_wx   <= s_wx + 1;
                s_ywa  <= s_lpar & s_wx(10 downto 1);
                s_ywd  <= std_logic_vector(s6_y);
                if s_wx(0) = '0' then s_yewe <= '1'; else s_yowe <= '1'; end if;
                s_cwa  <= s_lpar & s_wx(10 downto 3);
                s_cwdt <= std_logic_vector(s6_u) & std_logic_vector(s6_v);
                if s_wx(1 downto 0) = "01" then
                    if s_wx(2) = '0' then s_cewe <= '1'; else s_cowe <= '1'; end if;
                end if;
            end if;
            if s_av(12) = '1' and s_av(11) = '0' then
                s_lpar <= not s_lpar;                -- after the line's last read
            end if;

            -- detail: two 2-pixel sums four pixels apart
            if s_av(2) = '1' then
                s_yh(0) <= s6_y;
                for i in 1 to 5 loop
                    s_yh(i) <= s_yh(i - 1);
                end loop;
            end if;
            v_s0 := resize(s_yh(0), 9) + resize(s_yh(1), 9);
            v_s1 := resize(s_yh(4), 9) + resize(s_yh(5), 9);
            v_df := signed(resize(v_s0, 10)) - signed(resize(v_s1, 10));
            v_ab := unsigned(abs(v_df));
            if s_lead /= 7 then
                s_dn <= (others => '0');
            elsif v_ab(9 downto 7) /= 0 then
                s_dn <= (others => '1');
            else
                s_dn <= v_ab(6 downto 1);
            end if;

            -- cells along the line (the detail trails the pixel by two clocks; cells are counted with it)
            s_ce1 <= '0';
            if v_ls6 = '1' then
                s_lead <= (others => '0');
                s_ex   <= (others => '0');
                s_ec   <= (others => '0');
                s_cs   <= (others => '0');
            elsif s_av(4) = '1' then
                if s_lead /= 7 then
                    s_lead <= s_lead + 1;
                end if;
                if s_ex = 0 then
                    v_cs := resize(s_dn, 11);
                else
                    v_cs := s_cs + resize(s_dn, 11);
                end if;
                s_cs <= v_cs;
                if s_ex = s_cwd - 1 then
                    s_ex  <= (others => '0');
                    if s_ec /= 127 then
                        s_ec <= s_ec + 1;
                    end if;
                    if s_ec < 80 then
                        s_ce1 <= '1';
                    end if;
                    s_cc1 <= s_ec;
                    if s_psh = '1' then
                        v_add := resize(v_cs(10 downto 2), 11);
                    else
                        v_add := v_cs;
                    end if;
                    if s_el = 0 then
                        s_tot <= resize(v_add, 16);
                    else
                        s_tot <= s_car + resize(v_add, 16);
                    end if;
                else
                    s_ex <= s_ex + 1;
                end if;
            end if;
            s_car <= unsigned(s_caq);

            -- map rows down the field
            if s_frst = '1' then
                s_el <= (others => '0');
                s_er <= (others => '0');
                s_eb <= (others => '0');
            elsif v_le6 = '1' and s_er /= 24 then
                if s_el = s_rh - 1 then
                    s_el <= (others => '0');
                    s_er <= s_er + 1;
                    s_eb <= s_eb + 80;
                else
                    s_el <= s_el + 1;
                end if;
            end if;

            -- a cell's end: the column sum goes back; on the row's last line the cell's detail is eased
            -- into the map (one read of the old value, asked for here)
            s_cawe <= '0';
            s_irq  <= '0';
            if s_ce1 = '1' then
                s_cawe <= '1';
                s_cawa <= s_cc1;
                s_cawd <= std_logic_vector(s_tot);
                v_t := shift_right(s_tot, to_integer(s_esh));
                if v_t(15 downto 8) /= 0 then
                    s_en <= (others => '1');
                else
                    s_en <= v_t(7 downto 0);
                end if;
                s_ia <= s_eb + resize(s_cc1, 11);
                if s_el = s_rh - 1 and s_er /= 24 then
                    s_irq <= '1';
                end if;
            end if;
            s_irq1 <= s_irq; s_irq2 <= s_irq1;
            s_ce2  <= s_irq2;
            if s_irq2 = '1' then
                s_gold <= unsigned(s_gq);
            end if;
            s_ce3 <= s_ce2;
            if s_ce2 = '1' then
                s_gdf <= signed('0' & s_en) - signed('0' & s_gold);
            end if;
            s_ce4 <= s_ce3;
            if s_ce3 = '1' then
                s_gpr <= f_mul(s_gdf, s_alpha);
            end if;
            s_gwe <= '0';
            if s_ce4 = '1' then
                v_g := s_gpr + signed(resize(s_lfsr(3 downto 0), 14));
                v_n := signed(resize(s_gold, 10)) + resize(shift_right(v_g, 4), 10);
                if v_n < 0 then
                    s_gwd <= (others => '0');
                elsif v_n > 255 then
                    s_gwd <= (others => '1');
                else
                    s_gwd <= std_logic_vector(v_n(7 downto 0));
                end if;
                s_gwa <= s_ia;
                s_gwe <= not s_sw(3);
            end if;

            -- the map's read port: the cell's old value first, else the sequencer
            if s_irq = '1' then
                s_gra <= s_ia;
            else
                s_gra <= s_baddr;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The sequencer: one table of 80 rates for one map row
    ---------------------------------------------------------------------------
    p_bld : process(clk)
        variable v_sm : unsigned(9 downto 0);
        variable v_d  : signed(8 downto 0);
        variable v_f  : signed(13 downto 0);
        variable v_m  : unsigned(14 downto 0);
        variable v_e  : signed(10 downto 0);
        variable v_cap, v_x : unsigned(9 downto 0);
        variable v_dc : signed(8 downto 0);
        variable v_ad : unsigned(7 downto 0);
        variable v_dd : unsigned(14 downto 0);
        variable v_r  : unsigned(15 downto 0);
        variable v_q  : unsigned(23 downto 0);
    begin
        if rising_edge(clk) then
            -- the shared multiplier: s_ma x s_mb, valid two clocks after the operands (a wait of 2)
            s_mpl <= f_mul(s_ma, s_mb(2 downto 0));
            s_mph <= f_mul(s_ma, s_mb(5 downto 3));
            s_mp  <= resize(s_mpl, 19) + shift_left(resize(s_mph, 19), 3);
            s_xr  <= unsigned(s_xq);

            -- clocks since the map's read port was last given to this sequencer's address
            if s_irq = '1' then
                s_gc <= (others => '0');
            elsif s_gc /= 3 then
                s_gc <= s_gc + 1;
            end if;

            s_xwe   <= '0';
            s_twe_a <= '0';
            s_twe_b <= '0';

            if s_bgo = '1' then
                s_bbusy <= '1';
                s_bs    <= to_unsigned(1, 6);
                s_bw    <= (others => '0');
            elsif s_bw /= 0 then
                s_bw <= s_bw - 1;
            else
                case to_integer(s_bs) is
                    -- row addresses: the row above, the row, the row below (held at the ends)
                    when 1 =>
                        s_ba0 <= (others => '0');
                        s_bc  <= resize(s_brow, 7);
                        s_bs  <= to_unsigned(2, 6);
                    when 2 =>
                        if s_bc /= 0 then
                            s_ba0 <= s_ba0 + 80;
                            s_bc  <= s_bc - 1;
                        else
                            s_bs <= to_unsigned(3, 6);
                        end if;
                    when 3 =>
                        if s_brow = 0 then s_bam <= s_ba0; else s_bam <= s_ba0 - 80; end if;
                        if s_brow = 23 then s_bap <= s_ba0; else s_bap <= s_ba0 + 80; end if;
                        s_bc    <= (others => '0');
                        s_prow  <= s_php(14 downto 8) + resize(s_brow & "0", 7);
                        s_bs    <= to_unsigned(4, 6);

                    -- pass 1, left to right: the three rows [1 2 1], then the filter's forward run
                    when 4 =>
                        s_baddr <= s_bam;
                        s_gc    <= (others => '0');
                        s_bs    <= to_unsigned(5, 6);
                    when 5 =>
                        if s_gc = 3 and s_irq = '0' then
                            s_g0    <= unsigned(s_gq);
                            s_baddr <= s_ba0;
                            s_gc    <= (others => '0');
                            s_bs    <= to_unsigned(6, 6);
                        end if;
                    when 6 =>
                        if s_gc = 3 and s_irq = '0' then
                            s_g1    <= unsigned(s_gq);
                            s_baddr <= s_bap;
                            s_gc    <= (others => '0');
                            s_bs    <= to_unsigned(7, 6);
                        end if;
                    when 7 =>
                        if s_gc = 3 and s_irq = '0' then
                            v_sm := resize(s_g0, 10) + resize(s_g1 & '0', 10) + resize(unsigned(s_gq), 10) + 2;
                            s_v  <= v_sm(9 downto 2);
                            s_bs <= to_unsigned(8, 6);
                        end if;
                    when 8 =>
                        v_d  := signed('0' & s_v) - signed('0' & s_fs(11 downto 4));
                        s_ma <= resize(v_d, 13);
                        s_mb <= resize(s_beta, 6);
                        s_bw <= to_unsigned(2, 5);
                        s_bs <= to_unsigned(9, 6);
                    when 9 =>
                        if s_bc = 0 then
                            s_fs <= s_v & "0000";
                        else
                            v_f  := signed(resize(s_fs, 14)) + s_mp(13 downto 0);
                            s_fs <= unsigned(v_f(11 downto 0));
                        end if;
                        s_bs <= to_unsigned(10, 6);
                    when 10 =>
                        s_xwe <= '1';
                        s_xwa <= s_bc;
                        s_xwd <= x"00" & std_logic_vector(s_fs(11 downto 4));
                        s_bam <= s_bam + 1; s_ba0 <= s_ba0 + 1; s_bap <= s_bap + 1;
                        if s_bc = 79 then
                            s_xra <= to_unsigned(79, 7);
                            s_se  <= (others => '0');
                            s_bw  <= to_unsigned(3, 5);
                            s_bs  <= to_unsigned(11, 6);
                        else
                            s_bc <= s_bc + 1;
                            s_bs <= to_unsigned(4, 6);
                        end if;

                    -- pass 2, right to left: the filter's backward run; the row's sum
                    when 11 =>
                        v_d  := signed('0' & s_xr(7 downto 0)) - signed('0' & s_fs(11 downto 4));
                        s_ma <= resize(v_d, 13);
                        s_mb <= resize(s_beta, 6);
                        s_bw <= to_unsigned(2, 5);
                        s_bs <= to_unsigned(12, 6);
                    when 12 =>
                        v_f  := signed(resize(s_fs, 14)) + s_mp(13 downto 0);
                        s_fs <= unsigned(v_f(11 downto 0));
                        s_bs <= to_unsigned(13, 6);
                    when 13 =>
                        s_xwe <= '1';
                        s_xwa <= s_bc;
                        s_xwd <= x"00" & std_logic_vector(s_fs(11 downto 4));
                        s_se  <= s_se + resize(s_fs(11 downto 4), 15);
                        if s_bc = 0 then
                            s_bs <= to_unsigned(14, 6);
                        else
                            s_bc  <= s_bc - 1;
                            s_xra <= s_bc - 1;
                            s_bw  <= to_unsigned(2, 5);
                            s_bs  <= to_unsigned(11, 6);
                        end if;

                    -- the row's mean (sum / 80), the floor
                    when 14 =>
                        v_m := shift_right(s_se, 6) - shift_right(s_se, 8) + shift_right(s_se, 10);
                        if v_m(14 downto 8) /= 0 then
                            s_mean <= (others => '1');
                        elsif v_m(7 downto 0) = 0 then
                            s_mean <= to_unsigned(1, 8);
                        else
                            s_mean <= v_m(7 downto 0);
                        end if;
                        s_bs <= to_unsigned(15, 6);
                    when 15 =>
                        s_ma <= signed(resize(s_mean, 13));
                        s_mb <= resize(s_fl, 6);
                        s_bw <= to_unsigned(3, 5);
                        s_bs <= to_unsigned(16, 6);
                    when 16 =>
                        s_th  <= unsigned(s_mp(11 downto 4));
                        s_bc  <= (others => '0');
                        s_xra <= (others => '0');
                        s_sd  <= (others => '0');
                        s_bw  <= to_unsigned(3, 5);
                        s_bs  <= to_unsigned(17, 6);

                    -- pass 3: D = mean + Carve x (the clipped detail, or the clip turned round, + the swell)
                    when 17 =>
                        s_ev <= signed(resize(s_xr(7 downto 0), 10)) - signed(resize(s_th, 10));
                        -- the swell: a triangle as tall and as wide as Swell, here
                        v_dc := signed(resize(s_bc, 9)) - signed(resize(s_prow, 9));
                        v_dc := abs(v_dc);
                        v_ad := unsigned(v_dc(7 downto 0));
                        if v_ad < resize(s_amp, 8) then
                            s_trw <= s_amp - v_ad(3 downto 0);
                        else
                            s_trw <= (others => '0');
                        end if;
                        s_bs <= to_unsigned(29, 6);
                    when 29 =>
                        -- the clip (0 .. 4 x mean), or the clip turned round; both worked out side by side
                        v_cap := resize(s_mean & "00", 10);
                        v_e   := signed(resize(v_cap, 11)) - resize(s_ev, 11);
                        if s_ev < 0 then
                            if s_sw(0) = '1' then v_x := v_cap; else v_x := (others => '0'); end if;
                        elsif unsigned(s_ev) > v_cap then
                            if s_sw(0) = '1' then v_x := (others => '0'); else v_x := v_cap; end if;
                        else
                            if s_sw(0) = '1' then v_x := unsigned(v_e(9 downto 0)); else v_x := unsigned(s_ev); end if;
                        end if;
                        s_xb <= resize(v_x, 12);
                        s_bs <= to_unsigned(18, 6);
                    when 18 =>
                        s_ma <= signed(resize(s_mean, 13));
                        s_mb <= resize(s_trw, 6);
                        s_bw <= to_unsigned(2, 5);
                        s_bs <= to_unsigned(19, 6);
                    when 19 =>
                        s_xb <= s_xb + unsigned(s_mp(12 downto 1));
                        s_bs <= to_unsigned(20, 6);
                    when 20 =>
                        s_ma <= signed(resize(s_xb, 13));
                        s_mb <= s_k;
                        s_bw <= to_unsigned(2, 5);
                        s_bs <= to_unsigned(21, 6);
                    when 21 =>
                        v_dd  := resize(s_mean, 15) + unsigned(s_mp(18 downto 4));
                        if v_dd(14) = '1' then
                            s_dv <= (others => '1');
                        else
                            s_dv <= v_dd(13 downto 0);
                        end if;
                        s_bs <= to_unsigned(22, 6);
                    when 22 =>
                        s_xwe <= '1';
                        s_xwa <= s_bc;
                        s_xwd <= "00" & std_logic_vector(s_dv);
                        s_sd  <= s_sd + resize(s_dv, 20);
                        if s_bc = 79 then
                            s_bs <= to_unsigned(23, 6);
                        else
                            s_bc  <= s_bc + 1;
                            s_xra <= s_bc + 1;
                            s_bw  <= to_unsigned(2, 5);
                            s_bs  <= to_unsigned(17, 6);
                        end if;

                    -- sum(D) x 1024 / 80 (x 12.797), in two steps
                    when 23 =>
                        s_num <= shift_left(resize(s_sd, 24), 3) + shift_left(resize(s_sd, 24), 2);
                        s_dsh <= resize(shift_right(s_sd, 1), 24) + resize(shift_right(s_sd, 2), 24);
                        s_bs  <= to_unsigned(24, 6);
                    when 24 =>
                        s_num <= s_num + s_dsh;
                        s_dsh <= resize(shift_right(s_sd, 5), 24) + resize(shift_right(s_sd, 6), 24);
                        s_bs  <= to_unsigned(28, 6);
                    when 28 =>
                        s_num <= s_num + s_dsh;
                        s_bc  <= (others => '0');
                        s_xra <= (others => '0');
                        s_bw  <= to_unsigned(3, 5);
                        s_bs  <= to_unsigned(25, 6);

                    -- pass 4: rate = that / D, a bit a clock; kept between 1 / 16 and the top rate
                    when 25 =>
                        -- the quotient's low 15 bits; if the top 9 bits of the dividend already reach D the
                        -- rate is over the top anyway
                        s_dv   <= s_xr(13 downto 0);
                        s_dsh  <= s_num(14 downto 0) & "000000000";
                        s_drem <= resize(s_num(23 downto 15), 15);
                        if resize(s_num(23 downto 15), 14) >= s_xr(13 downto 0) then s_dov <= '1'; else s_dov <= '0'; end if;
                        s_dq   <= (others => '0');
                        s_dn2  <= to_unsigned(15, 5);
                        s_bs   <= to_unsigned(26, 6);
                    when 26 =>
                        v_dd := s_drem(13 downto 0) & s_dsh(23);
                        if v_dd >= resize(s_dv, 15) then
                            s_drem <= v_dd - resize(s_dv, 15);
                            s_dq   <= s_dq(22 downto 0) & '1';
                        else
                            s_drem <= v_dd;
                            s_dq   <= s_dq(22 downto 0) & '0';
                        end if;
                        s_dsh <= s_dsh(22 downto 0) & '0';
                        s_dn2 <= s_dn2 - 1;
                        if s_dn2 = 1 then
                            s_bs <= to_unsigned(27, 6);
                        end if;
                    when 27 =>
                        v_q := s_dq;
                        if s_dov = '1' or v_q(23 downto 14) /= 0 or v_q(13 downto 0) > s_rmax then
                            v_r := resize(s_rmax, 16);
                        elsif v_q(13 downto 0) < 64 then
                            v_r := to_unsigned(64, 16);
                        else
                            v_r := resize(v_q(13 downto 0), 16);
                        end if;
                        s_twd <= std_logic_vector(v_r);
                        s_twa <= s_brow(1) & s_bc;
                        if s_brow(0) = '0' then s_twe_a <= '1'; else s_twe_b <= '1'; end if;
                        if s_bc = 79 then
                            s_bbusy <= '0';
                            s_bs    <= to_unsigned(0, 6);
                        else
                            s_bc  <= s_bc + 1;
                            s_xra <= s_bc + 1;
                            s_bw  <= to_unsigned(2, 5);
                            s_bs  <= to_unsigned(25, 6);
                        end if;
                    when others =>
                        null;
                end case;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Lines: the two map rows a line lies between, and the blend. The next
    -- line's values are worked out when a line ends
    ---------------------------------------------------------------------------
    p_line : process(clk)
        variable v_le : std_logic;
        variable v_a  : unsigned(5 downto 0);
        variable v_e, v_o : unsigned(4 downto 0);
        variable v_na : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            v_le := s_av(2) and not s_av(1);

            s_lrow  <= '0';
            s_lrow1 <= s_lrow;
            s_lgo   <= '0';
            if s_frst = '1' then
                s_yl   <= -signed(resize(s_rh(5 downto 1), 7));
                s_b    <= (others => '0');
                s_aacc <= (others => '0');
                s_lrow <= '1';
            elsif v_le = '1' then
                if s_yl = signed(resize(s_rh, 7)) - 1 and s_b /= 22 then
                    s_yl   <= (others => '0');
                    s_b    <= s_b + 1;
                    s_aacc <= (others => '0');
                    s_lgo  <= '1';
                    s_lreq <= s_b + 3;
                elsif s_yl = -1 then
                    s_yl   <= (others => '0');
                    s_lgo  <= '1';
                    s_lreq <= to_unsigned(2, 5);
                elsif s_yl < 0 then
                    s_yl <= s_yl + 1;
                else
                    if s_yl /= 63 then
                        s_yl <= s_yl + 1;
                    end if;
                    v_na := s_aacc + resize(s_ainc, 14);
                    if v_na(13) = '1' then
                        s_aacc <= to_unsigned(8192, 14);
                    else
                        s_aacc <= v_na;
                    end if;
                end if;
                s_lrow <= '1';
            end if;
            if s_lz = '1' then
                s_lrow <= '1';           -- the first line again, once its two tables are built
            end if;

            -- the weight of the odd row's position; the tables' slots
            if s_lrow = '1' then
                v_a := s_aacc(13 downto 8);
                if s_b(0) = '0' then
                    v_e := s_b; v_o := s_b + 1;
                    s_w <= v_a;
                else
                    v_e := s_b + 1; v_o := s_b;
                    s_w <= to_unsigned(32, 6) - v_a;
                end if;
                s_sla <= v_e(1);
                s_slb <= v_o(1);
            end if;

            -- level rules: where the 1080-line row count passes a multiple of 64
            if v_le = '1' then
                s_vyq <= s_vy(14);
                if s_vy(14) /= s_vyq then s_hr1 <= '1'; else s_hr1 <= '0'; end if;
                s_hr2 <= s_hr1;
            end if;
            s_hrule <= s_hr1 or (s_hr2 and s_two);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The two running positions: each steps by its cell's rate and moves to
    -- the next cell's rate when the cell's pixels are used up
    ---------------------------------------------------------------------------
    p_dda : process(clk)
        variable v_cw : signed(15 downto 0);
        variable v_aa, v_ab : boolean;
    begin
        if rising_edge(clk) then
            v_cw := signed(resize(s_cwd & "0000000000", 16));

            -- once the coming line's slots are known (hblank)
            if s_lrow1 = '1' then
                s_di <= to_unsigned(1, 3);
            elsif s_di /= 0 and s_di /= 7 then
                s_di <= s_di + 1;
            end if;

            -- cell width less the rate after next, ready for when that rate becomes the one in use
            s_cmna <= v_cw - signed(resize(s_rna, 16));
            s_cmnb <= v_cw - signed(resize(s_rnb, 16));
            s_adva <= '0';
            s_advb <= '0';

            case to_integer(s_di) is
                when 1 =>
                    s_tra <= s_sla & "0000000";
                    s_trb <= s_slb & "0000000";
                    s_sa  <= (others => '0');
                    s_sb  <= (others => '0');
                    s_ra  <= v_cw;
                    s_rb  <= v_cw;
                when 3 =>
                    s_rca <= unsigned(s_taq(13 downto 0));
                    s_rcb <= unsigned(s_tbq(13 downto 0));
                    s_tra <= s_tra + 1;
                    s_trb <= s_trb + 1;
                when 5 =>
                    s_rna <= unsigned(s_taq(13 downto 0));
                    s_rnb <= unsigned(s_tbq(13 downto 0));
                    s_cma <= v_cw - signed(resize(s_rca, 16));
                    s_cmb <= v_cw - signed(resize(s_rcb, 16));
                    s_tra <= s_tra + 1;
                    s_trb <= s_trb + 1;
                when others =>
                    -- a step: the position moves on by the rate; what is left of the cell goes down by it, and
                    -- when that is used up the cell's width is added (both sums made side by side). The next
                    -- cell's rate takes over a clock later: cells are at least two clocks long
                    if s_av(1) = '1' then
                        v_aa := s_ra <= signed(resize(s_rca, 16));
                        s_sa <= s_sa + resize(s_rca, 21);
                        if v_aa then
                            s_ra   <= s_ra + s_cma;
                            s_adva <= '1';
                        else
                            s_ra <= s_ra - signed(resize(s_rca, 16));
                        end if;
                        v_ab := s_rb <= signed(resize(s_rcb, 16));
                        s_sb <= s_sb + resize(s_rcb, 21);
                        if v_ab then
                            s_rb   <= s_rb + s_cmb;
                            s_advb <= '1';
                        else
                            s_rb <= s_rb - signed(resize(s_rcb, 16));
                        end if;
                    end if;
                    if s_adva = '1' then
                        s_rca <= s_rna;
                        s_cma <= s_cmna;
                        s_rna <= unsigned(s_taq(13 downto 0));
                        s_tra <= s_tra + 1;
                    end if;
                    if s_advb = '1' then
                        s_rcb <= s_rnb;
                        s_cmb <= s_cmnb;
                        s_rnb <= unsigned(s_tbq(13 downto 0));
                        s_trb <= s_trb + 1;
                    end if;
            end case;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Read and draw
    ---------------------------------------------------------------------------
    p_draw : process(clk)
        variable v_s   : signed(19 downto 0);
        variable v_p   : signed(19 downto 0);
        variable v_i   : unsigned(10 downto 0);
        variable v_j   : unsigned(8 downto 0);
        variable v_lim : unsigned(10 downto 0);
        variable v_rs  : unsigned(14 downto 0);
        variable v_gt  : signed(9 downto 0);
        variable v_gd  : signed(11 downto 0);
        variable v_y8  : unsigned(7 downto 0);
        variable v_l   : unsigned(16 downto 0);
        variable v_y   : unsigned(10 downto 0);
        variable v_c   : signed(12 downto 0);
        variable v_rb  : std_logic;
        variable v_i3  : unsigned(12 downto 0);
        variable v_m   : signed(9 downto 0);
        variable v_fn  : signed(11 downto 0);
        variable v_nx, v_pv : unsigned(9 downto 0);
        variable v_f   : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- t6 .. t8: the pixel's source = even-row position + weight x (odd - even), 11.4
            s6_d  <= signed(resize(s_sb(20 downto 6), 16)) - signed(resize(s_sa(20 downto 6), 16));
            s6_a  <= s_sa(20 downto 6);
            s7_pl <= f_mul(s6_d, s_w(2 downto 0));
            s7_ph <= f_mul(s6_d, s_w(5 downto 3));
            s7_a  <= s6_a;
            v_p   := resize(s7_pl, 20) + shift_left(resize(s7_ph, 20), 3);
            v_s   := signed(resize(s7_a, 20)) + shift_right(v_p, 5);
            v_lim := s_wm1 - 4;          -- the last chroma sample read (quarter pixel + 1) is one that was written
            if v_s < 0 then
                s8_i <= (others => '0'); s8_f <= (others => '0');
            elsif unsigned(v_s(14 downto 4)) > v_lim or v_s(19 downto 15) /= 0 then
                s8_i <= v_lim; s8_f <= (others => '1');
            else
                s8_i <= unsigned(v_s(14 downto 4)); s8_f <= unsigned(v_s(3 downto 0));
            end if;

            -- t9: addresses in the other bank: pixels i and i + 1, quarter pixels j and j + 1
            v_i := s8_i;
            v_j := v_i(10 downto 2);
            s_yea <= (not s_lpar) & resize(shift_right(v_i + 1, 1), 10);
            s_yoa <= (not s_lpar) & v_i(10 downto 1);
            s_cea <= (not s_lpar) & resize(shift_right(v_j + 1, 1), 8);
            s_coa <= (not s_lpar) & v_j(8 downto 1);
            s9_par  <= v_i(0);
            s9_cpar <= v_j(0);
            s9_f    <= s8_f;
            s9_cf   <= v_i(1 downto 0) & s8_f(3 downto 2);
            -- an upright rule where the source passes a multiple of a thirtieth of the width (64 pixels at
            -- 1080, 42.7 at 720p; 32 at SD, which is the same share of the height)
            v_i3 := resize(v_i, 13) + resize(v_i & '0', 13);
            if s_cwd(4 downto 3) = "11" then
                v_rb := v_i(6);
            elsif s_cwd(4 downto 3) = "10" then
                v_rb := v_i3(7);
            else
                v_rb := v_i(5);
            end if;
            s9_rb   <= v_rb;
            if v_rb /= s9_rb and s_av(4) = '1' and s_av(5) = '1' then s9_rule <= '1'; else s9_rule <= '0'; end if;
            s9_rule2 <= s9_rule;
            s_ruled(10) <= (s9_rule or (s9_rule2 and s_cwd(4)) or s_hrule) and s_sw(2);
            for i in 11 to 16 loop
                s_ruled(i) <= s_ruled(i - 1);
            end loop;
            s10_par <= s9_par; s10_cpar <= s9_cpar; s10_f <= s9_f; s10_cf <= s9_cf;

            -- t11: the two samples either side
            if s10_par = '0' then
                s11_ya <= unsigned(s_yeq); s11_yb <= unsigned(s_yoq);
            else
                s11_ya <= unsigned(s_yoq); s11_yb <= unsigned(s_yeq);
            end if;
            if s10_cpar = '0' then
                s11_ua <= unsigned(s_ceq(15 downto 8)); s11_ub <= unsigned(s_coq(15 downto 8));
                s11_va <= unsigned(s_ceq(7 downto 0));  s11_vb <= unsigned(s_coq(7 downto 0));
            else
                s11_ua <= unsigned(s_coq(15 downto 8)); s11_ub <= unsigned(s_ceq(15 downto 8));
                s11_va <= unsigned(s_coq(7 downto 0));  s11_vb <= unsigned(s_ceq(7 downto 0));
            end if;
            s11_f <= s10_f; s11_cf <= s10_cf;

            -- t12 .. t14: the blend between them
            s12_dy <= signed('0' & s11_yb) - signed('0' & s11_ya);
            s12_du <= signed('0' & s11_ub) - signed('0' & s11_ua);
            s12_dv <= signed('0' & s11_vb) - signed('0' & s11_va);
            s12_ya <= s11_ya; s12_ua <= s11_ua; s12_va <= s11_va;
            s12_f  <= s11_f;  s12_cf <= s11_cf;
            s13_py <= f_mul(s12_dy, s12_f);
            s13_pu <= f_mul(s12_du, s12_cf);
            s13_pv <= f_mul(s12_dv, s12_cf);
            s13_ya <= s12_ya; s13_ua <= s12_ua; s13_va <= s12_va;
            v_m := signed(resize(s13_ya, 10)) + resize(shift_right(s13_py, 4), 10);
            s14_y <= unsigned(v_m(7 downto 0));
            v_m := signed(resize(s13_ua, 10)) + resize(shift_right(s13_pu, 4), 10);
            s14_u <= unsigned(v_m(7 downto 0));
            v_m := signed(resize(s13_va, 10)) + resize(shift_right(s13_pv, 4), 10);
            s14_v <= unsigned(v_m(7 downto 0));

            -- folds: a gain from the squeeze (the two rows' rates, 16 = 1), eased along the line
            v_rs := resize(s_rca, 15) + resize(s_rcb, 15);
            v_gt := to_signed(160, 10) - signed(resize(v_rs(14 downto 6), 10));
            if s_sw(1) = '0' then
                s_fgt <= to_unsigned(128, 8);
            elsif v_gt < 40 then
                s_fgt <= to_unsigned(40, 8);
            else
                s_fgt <= unsigned(v_gt(7 downto 0));
            end if;
            v_gd := signed(resize(s_fgt & "000", 12)) - signed(resize(s_fg, 12));
            v_fn := signed(resize(s_fg, 12)) + shift_right(v_gd, 3);
            s_fg <= unsigned(v_fn(10 downto 0));

            -- t15, t16: luma (turned over for the negative paints) x the fold gain; chroma x Paint
            if s_inv = '1' then v_y8 := not s14_y; else v_y8 := s14_y; end if;
            s15_ll <= f_mul(signed('0' & v_y8), s_fg(6 downto 3));
            s15_lh <= f_mul(signed('0' & v_y8), s_fg(10 downto 7));
            s15_pu <= f_mul(signed('0' & s14_u) - 128, s_cgm);
            s15_pv <= f_mul(signed('0' & s14_v) - 128, s_cgm);
            v_l := unsigned(resize(s15_ll, 17)) + shift_left(unsigned(resize(s15_lh, 17)), 4);
            if v_l(16 downto 15) /= 0 then s16_l <= (others => '1'); else s16_l <= v_l(14 downto 7); end if;
            if s_cgn = '1' then
                s16_cu <= -resize(shift_right(s15_pu, 5), 11);
                s16_cv <= -resize(shift_right(s15_pv, 5), 11);
            else
                s16_cu <= resize(shift_right(s15_pu, 5), 11);
                s16_cv <= resize(shift_right(s15_pv, 5), 11);
            end if;

            -- t17: to 10 bits (64 + 2.75 x), chroma x 4 + the paint's tint; the rules
            v_y := to_unsigned(64, 11) + resize(s16_l & '0', 11) + resize(s16_l(7 downto 1), 11) + resize(s16_l(7 downto 2), 11);
            if s_ruled(16) = '1' then
                s17_y <= to_unsigned(300, 10) + resize(v_y(10 downto 1), 10);
            else
                s17_y <= v_y(9 downto 0);
            end if;
            v_c := to_signed(512, 13) + shift_left(resize(s16_cu, 13), 2) + resize(s_tu, 13);
            if v_c < 16 then s17_u <= to_unsigned(16, 10); elsif v_c > 1007 then s17_u <= to_unsigned(1007, 10);
            else s17_u <= unsigned(v_c(9 downto 0)); end if;
            v_c := to_signed(512, 13) + shift_left(resize(s16_cv, 13), 2) + resize(s_tv, 13);
            if v_c < 16 then s17_v <= to_unsigned(16, 10); elsif v_c > 1007 then s17_v <= to_unsigned(1007, 10);
            else s17_v <= unsigned(v_c(9 downto 0)); end if;

            -- t19: [1 2 1] / 4 on Y, U and V, the line's end pixels repeated
            s18_y <= s17_y; s18_u <= s17_u; s18_v <= s17_v;
            s19_py <= s18_y; s19_pu <= s18_u; s19_pv <= s18_v;
            if s_av(13) = '1' then v_nx := s17_y; else v_nx := s18_y; end if;
            if s_av(15) = '1' then v_pv := s19_py; else v_pv := s18_y; end if;
            v_f := resize(v_nx, 12) + resize(s18_y & '0', 12) + resize(v_pv, 12) + 2;
            s19_y <= v_f(11 downto 2);
            if s_av(13) = '1' then v_nx := s17_u; else v_nx := s18_u; end if;
            if s_av(15) = '1' then v_pv := s19_pu; else v_pv := s18_u; end if;
            v_f := resize(v_nx, 12) + resize(s18_u & '0', 12) + resize(v_pv, 12) + 2;
            s19_u <= v_f(11 downto 2);
            if s_av(13) = '1' then v_nx := s17_v; else v_nx := s18_v; end if;
            if s_av(15) = '1' then v_pv := s19_pv; else v_pv := s18_v; end if;
            v_f := resize(v_nx, 12) + resize(s18_v & '0', 12) + resize(v_pv, 12) + 2;
            s19_v <= v_f(11 downto 2);

            -- t20: gate (U and V exchanged for the hardware)
            if s_av(15) = '1' then
                s_out.y <= std_logic_vector(s19_y);
                s_out.u <= std_logic_vector(s19_v);
                s_out.v <= std_logic_vector(s19_u);
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= s_av(15);
            s_out.field_n <= s_sy(19)(2);
            s_out.vsync_n <= s_sy(19)(1);
            s_out.hsync_n <= s_sy(19)(0);
        end if;
    end process;

    data_out <= s_out;

    ---------------------------------------------------------------------------
    -- Sequencer: once a field, in vertical blanking: the controls, then the
    -- tables of the first two map rows; later rows are asked for as the
    -- lines reach them
    ---------------------------------------------------------------------------
    p_seq : process(clk)
        variable v_k  : unsigned(9 downto 0);
        variable v_w  : unsigned(14 downto 0);
        variable v_c  : unsigned(15 downto 0);
    begin
        if rising_edge(clk) then
            s_frst <= '0';
            s_lz   <= '0';
            s_bgo  <= '0';
            if s_lgo = '1' and s_lreq <= 23 then
                s_pend <= '1';
                s_prq  <= s_lreq;
            end if;

            if s_fld = '1' then
                -- knobs hold inside +-3 counts (they follow freely for the first 15 fields)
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
                v_k := unsigned(registers_in(7));
                if s_nf /= 15 or f_move(v_k, s_h12) then s_h12 <= v_k; end if;
                if s_nf /= 15 then s_nf <= s_nf + 1; end if;
                s_sw   <= registers_in(6)(4 downto 0);
                s_fcq2 <= s_fcq2 + resize(s_fstep, 12);
                s_st   <= to_unsigned(1, 4);
            else
                case to_integer(s_st) is
                    when 1 =>
                        -- Reach: the filter's step 16 .. 3 sixteenths; Floor 0 .. 15 sixteenths of the mean;
                        -- Lag: the map's step 16 .. 1 sixteenths; Swell 0 .. 15; Carve 0 .. 62 sixteenths
                        v_w     := resize(s_h1 & "0000", 15) - resize(s_h1 & '0', 15);
                        s_beta  <= to_unsigned(16, 5) - resize(v_w(13 downto 10), 5);
                        s_fl    <= s_h2(9 downto 6);
                        s_alpha <= to_unsigned(16, 5) - resize(s_h3(9 downto 6), 5);
                        s_amp   <= s_h4(9 downto 6);
                        v_c     := resize(s_h12 & "000000", 16) - resize(s_h12, 16);
                        s_k     <= v_c(15 downto 10);
                        s_zi    <= s_h5(9 downto 7);
                        s_vk    <= s_h6(9 downto 5);
                        if s_h6 >= 992 then s_vfull <= '1'; else s_vfull <= '0'; end if;
                        s_php   <= s_php + resize(s_fstep & "0000", 15) + resize(s_fstep, 15);
                        s_st    <= to_unsigned(2, 4);
                    when 2 =>
                        case to_integer(s_zi) is
                            when 0 => s_cgm <= to_unsigned(32, 6); s_cgn <= '0'; s_tu <= to_signed(0, 9);   s_tv <= to_signed(0, 9);   s_inv <= '0';
                            when 1 => s_cgm <= to_unsigned(52, 6); s_cgn <= '0'; s_tu <= to_signed(0, 9);   s_tv <= to_signed(0, 9);   s_inv <= '0';
                            when 2 => s_cgm <= to_unsigned(0, 6);  s_cgn <= '0'; s_tu <= to_signed(0, 9);   s_tv <= to_signed(0, 9);   s_inv <= '0';
                            when 3 => s_cgm <= to_unsigned(0, 6);  s_cgn <= '0'; s_tu <= to_signed(-40, 9); s_tv <= to_signed(36, 9);  s_inv <= '0';
                            when 4 => s_cgm <= to_unsigned(0, 6);  s_cgn <= '0'; s_tu <= to_signed(56, 9);  s_tv <= to_signed(-36, 9); s_inv <= '0';
                            when 5 => s_cgm <= to_unsigned(12, 6); s_cgn <= '0'; s_tu <= to_signed(10, 9);  s_tv <= to_signed(60, 9);  s_inv <= '0';
                            when 6 => s_cgm <= to_unsigned(32, 6); s_cgn <= '1'; s_tu <= to_signed(0, 9);   s_tv <= to_signed(0, 9);   s_inv <= '1';
                            when others => s_cgm <= to_unsigned(0, 6); s_cgn <= '0'; s_tu <= to_signed(48, 9); s_tv <= to_signed(-30, 9); s_inv <= '1';
                        end case;
                        -- the counters start over; then the first two rows' tables
                        s_frst <= '1';
                        s_pend <= '0';
                        s_brow <= to_unsigned(0, 5);
                        s_bgo  <= '1';
                        s_st   <= to_unsigned(3, 4);
                    when 3 =>
                        s_st <= to_unsigned(4, 4);
                    when 4 =>
                        if s_bbusy = '0' then
                            s_brow <= to_unsigned(1, 5);
                            s_bgo  <= '1';
                            s_st   <= to_unsigned(5, 4);
                        end if;
                    when 5 =>
                        s_st <= to_unsigned(6, 4);
                    when 6 =>
                        if s_bbusy = '0' then
                            s_lz <= '1';
                            s_st <= to_unsigned(0, 4);
                        end if;
                    when others =>
                        -- during the field: the row two below the upper one, as each pair of rows begins
                        if s_pend = '1' and s_bbusy = '0' and s_bgo = '0' then
                            s_brow <= s_prq;
                            s_bgo  <= '1';
                            s_pend <= '0';
                        end if;
                end case;
            end if;
        end if;
    end process;

end architecture carve;
