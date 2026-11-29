-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Automaton v0.1.1 -- Tenbit: one-dimensional cellular automata, one generation per cell row, scrolling forever.
--
-- The machine:
--   stored   two 1024 x 8 line stores (ping-pong by cell-row parity) hold the previous and the current generation,
--            one word per cell {state 2, camera pick 1, age 4, camera side 1}; a 1024 x 6 seed store carries row 1 of this field
--            to the top of the next (the diagram scrolls 0.4 cell rows per field and never restarts); a 1024 x 8
--            rank RAM holds each cell's golden-ratio seed rank (rebuilt every field).
--   per pixel  a cell DDA (any cell size, coverage-blended edges) walks the row; on the first scan line of a cell
--            row every cell's next state is looked up in the rule ROM (8 families x 8 rules x 64 neighbourhoods)
--            from the previous row's (left, centre, right), alloyed between two neighbouring rules by a cell hash,
--            then cleared by the renewal light cone, overwritten by firing seeds, aged, and written back; the other
--            scan lines of the row re-read it.  Colour = palette (state, age), or the live / dead boundaries (Contour).
--   per line   row bookkeeping (virtual-1080 row accumulator, parity, generation, epoch phase, skew offset), the
--            row hash, the DDA start (one serial multiply), and two priming reads for the neighbourhood window.
--   per field  the vblank sequencer (one serial multiplier, one serial divider): glides, cell size, cell count,
--            renewal epoch, scroll, seeds, rule alloy, age gains, camera threshold, skew; then the seed-rank sweep.
--   camera   the camera (or the Osc) never touches the evolution.  Its AC-coupled depth |luma - mean| x K6 is compared,
--            per cell on the generation line, with the cell's hash (keyed on cell and generation, so the dither scrolls
--            with the diagram): picked cells are drawn at the camera's tonal end (bright: a dead cell becomes state 3 at
--            its bright end; dark: a live cell drops to the ground).  Greys become a density of picked cells, a
--            halftone made of the automaton's own cells, while the automaton scrolls on undisturbed.
--
--   K1  Mode     Elementary / Totalistic / Cyclic / Reversible / Percolate / Traffic / Pascal / Alloy
--   K2  Rule     which rule of the family (8, alloyed between neighbours); Percolate: the probability
--   K3  Cell     cell size 2 .. 16 virtual px
--   K4  Skew     each generation shifted by a fraction of a cell (lean left .. right)
--   K5  Age      flat state colours .. long afterglow tails and white-hot persistence
--   K6  Camera   the depth of the camera halftone (0 = exactly the black-input picture)
--   S7  Render   Cells / Contour     S8  Mirror  Off / On     S9  Edge  Wrap / Wall     S10 Palette Signal / Litho
--   S11 Source   Video / Osc         P12 SEEDS   one seed .. turbulence
--
-- Shell (from heirloom/lozenge, onevolt/gyre): generated avid, one latency, virtual-1080 coordinates, the slewed
-- camera path, output conditioning with the per-line resync (luma [1 2 1]/4, chroma one 9-tap box, luma 13/16),
-- blanking gate, sync and avid delay rings in block RAM.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.automaton_pkg.all;
use work.all;

architecture automaton of program_top is
    constant C_LAT : integer := 32;   -- = processing_delay_clks (the chroma box centre lags its newest input by 4 pixels:
                                      -- the output register is stage 29, the syncs and avid are aligned to its content)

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
    -- timing class: 0 = 1080 (1 virtual px per px), 1 = 720p (1.5), 2 = SD (2)
    function f_cls(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 4 | 8 | 12 => return to_unsigned(2, 2);
            when 5 | 6 | 14     => return to_unsigned(1, 2);
            when others         => return to_unsigned(0, 2);
        end case;
    end function;
    -- smallest cell (Q8 octaves above 2 virtual px): two real lines (progressive), one field line (interlaced)
    function f_emin(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(295, 10);
            when 4          => return to_unsigned(300, 10);
            when 8 | 12     => return to_unsigned(232, 10);
            when 5 | 6 | 14 => return to_unsigned(152, 10);
            when others     => return to_unsigned(0, 10);
        end case;
    end function;
    -- the Osc's line step: (ys x 61) >> 8
    function f_oys(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(271, 10);
            when 4          => return to_unsigned(137, 10);
            when 8          => return to_unsigned(228, 10);
            when 12         => return to_unsigned(114, 10);
            when 5 | 6 | 14 => return to_unsigned(91, 10);
            when 1 | 2 | 10 => return to_unsigned(122, 10);
            when others     => return to_unsigned(61, 10);
        end case;
    end function;
    function f_tri7(v : unsigned(7 downto 0)) return unsigned is
    begin
        if v(7) = '1' then return not v(6 downto 0); else return v(6 downto 0); end if;
    end function;
    -- 16-bit phase -> triangle -16384 .. 16383
    function f_tri(p : unsigned(15 downto 0)) return signed is
        variable x : unsigned(14 downto 0);
    begin
        if p(15) = '1' then x := not p(14 downto 0); else x := p(14 downto 0); end if;
        return signed(resize(x, 16)) - to_signed(16384, 16);
    end function;
    -- per-mode constants: seed re-fire period exponent (8 = once per epoch), seed-state kind, K2 kind, alloy
    function f_tk(m : unsigned(2 downto 0)) return unsigned is
    begin
        case to_integer(m) is
            when 2      => return to_unsigned(5, 4);
            when 4      => return to_unsigned(6, 4);
            when 5      => return to_unsigned(3, 4);
            when others => return to_unsigned(8, 4);
        end case;
    end function;
    function f_sk(m : unsigned(2 downto 0)) return unsigned is
    begin
        case to_integer(m) is
            when 1 | 5  => return to_unsigned(1, 2);
            when 2      => return to_unsigned(2, 2);
            when 3      => return to_unsigned(3, 2);
            when others => return to_unsigned(0, 2);
        end case;
    end function;
    -- state -> colour state (the reversible family shows cur + prev, so a blinking cell reads as one colour)
    function f_dmap(rev : std_logic; s : unsigned(1 downto 0)) return unsigned is
    begin
        if rev = '1' and s = 2 then return to_unsigned(1, 2); end if;
        return s;
    end function;
    -- seed / random states 1 2 3 1 by b
    function f_seedst(b : unsigned(1 downto 0)) return unsigned is
    begin
        case to_integer(b) is
            when 0      => return to_unsigned(1, 2);
            when 1      => return to_unsigned(2, 2);
            when 2      => return to_unsigned(3, 2);
            when others => return to_unsigned(1, 2);
        end case;
    end function;

    ---------------------------------------------------------------------------
    -- memories
    ---------------------------------------------------------------------------
    attribute no_rw_check : boolean;
    -- line stores: {A 2, dec 1, age 4, 0}
    type t_bank is array (0 to 1023) of std_logic_vector(7 downto 0);
    signal bank0, bank1 : t_bank := (others => x"0F");
    attribute no_rw_check of bank0 : signal is true;
    attribute no_rw_check of bank1 : signal is true;
    signal b0_ra, b1_ra, bw_a : unsigned(9 downto 0) := (others => '0');
    signal b0_q, b1_q : std_logic_vector(7 downto 0) := x"0F";
    signal b0_we, b1_we : std_logic := '0';
    signal bw_d : std_logic_vector(7 downto 0) := x"0F";
    -- seed store {A 2, age 4}
    type t_st is array (0 to 1023) of std_logic_vector(7 downto 0);
    signal st : t_st := (others => x"0F");
    attribute no_rw_check of st : signal is true;
    signal st_ra, st_wa : unsigned(9 downto 0) := (others => '0');
    signal st_q, st_wd : std_logic_vector(7 downto 0) := x"0F";
    signal st_we : std_logic := '0';
    -- seed ranks
    type t_rk is array (0 to 1023) of std_logic_vector(7 downto 0);
    signal rkr : t_rk := (others => x"FF");
    attribute no_rw_check of rkr : signal is true;
    signal rk_ra, rk_wa : unsigned(9 downto 0) := (others => '0');
    signal rk_q, rk_wd : std_logic_vector(7 downto 0) := x"FF";
    signal rk_we : std_logic := '0';
    -- ROMs
    signal ru_a : unsigned(11 downto 0) := (others => '0');
    signal ru_q : std_logic_vector(1 downto 0) := "00";
    signal pa_a : unsigned(7 downto 0) := (others => '0');
    signal pa_q : std_logic_vector(31 downto 0) := (others => '0');
    signal ex_a : unsigned(7 downto 0) := (others => '0');
    signal ex_q : std_logic_vector(15 downto 0) := (others => '0');
    -- camera cell store: one 12-bit vertical-slew state per 8-pixel cell
    type t_lb is array (0 to 255) of std_logic_vector(15 downto 0);
    signal lb : t_lb := (others => x"0000");
    attribute no_rw_check of lb : signal is true;
    signal s_lb_wa, s_lb_ra : unsigned(7 downto 0) := (others => '0');
    signal s_lb_wd : std_logic_vector(15 downto 0) := x"0000";
    signal s_lb_we : std_logic := '0';
    signal s_lb_q  : std_logic_vector(15 downto 0) := x"0000";
    -- chroma box delay ring (8 back)
    type t_dl is array (0 to 15) of std_logic_vector(31 downto 0);
    signal da : t_dl := (others => (others => '0'));
    attribute no_rw_check of da : signal is true;
    signal s_dp : unsigned(3 downto 0) := to_unsigned(0, 4);
    signal s_dr : unsigned(3 downto 0) := to_unsigned(10, 4);
    signal s_qa, s_fa : std_logic_vector(31 downto 0) := (others => '0');
    -- sync ring and late avid taps
    type t_yr is array (0 to 255) of std_logic_vector(3 downto 0);
    signal yr : t_yr := (others => "1111");
    attribute no_rw_check of yr : signal is true;
    signal y_wp, y_rp : unsigned(7 downto 0) := (others => '0');
    signal y_q  : std_logic_vector(3 downto 0) := "1111";
    type t_ar is array (0 to 255) of std_logic_vector(1 downto 0);
    signal ar : t_ar := (others => "00");
    attribute no_rw_check of ar : signal is true;
    signal a_rp : unsigned(7 downto 0) := (others => '0');
    signal a_q  : std_logic_vector(1 downto 0) := "00";
    -- the coverage lam4 carried from stage 3 to stage 21 in a ring (written at y_wp, read 16 + 2 later)
    type t_lr is array (0 to 255) of std_logic_vector(7 downto 0);
    signal lr : t_lr := (others => x"00");
    attribute no_rw_check of lr : signal is true;
    signal l_rp : unsigned(7 downto 0) := (others => '0');
    -- stage 4 -> stage 11 ring: {p_c 6, ev, first, cfl}
    type t_cr is array (0 to 255) of std_logic_vector(15 downto 0);
    signal cr : t_cr := (others => x"0000");
    attribute no_rw_check of cr : signal is true;
    signal cr_rp : unsigned(7 downto 0) := (others => '0');
    signal cr_q  : std_logic_vector(15 downto 0) := x"0000";
    signal l_q  : std_logic_vector(7 downto 0) := x"00";

    ---------------------------------------------------------------------------
    -- shell: timing, zone, width, generated avid, oscillator, camera path
    ---------------------------------------------------------------------------
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_ys   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_cls  : unsigned(1 downto 0) := (others => '0');
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(11 downto 0) := (others => '0');
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);

    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_wm1 : unsigned(11 downto 0) := to_unsigned(1919, 12);
    signal g_start : std_logic := '0';

    signal s_ox  : unsigned(15 downto 0) := (others => '0');
    signal s_oy  : unsigned(15 downto 0) := (others => '0');
    signal s_ot  : unsigned(7 downto 0) := (others => '0');
    signal s_oxs : unsigned(8 downto 0) := to_unsigned(68, 9);
    signal s_oys : unsigned(9 downto 0) := to_unsigned(61, 10);
    signal s_osum : unsigned(7 downto 0) := (others => '0');

    signal s_wcol  : unsigned(10 downto 0) := (others => '0');
    signal s_lin   : unsigned(7 downto 0) := (others => '0');
    signal s_lav, s_f1, s_f2 : std_logic := '0';
    signal s_lc    : unsigned(2 downto 0) := (others => '0');
    signal s_lcell, s_fcell, s_wcell : unsigned(7 downto 0) := (others => '0');
    signal s_acc, s_sum8 : unsigned(10 downto 0) := (others => '0');
    signal s_cur, s_old, s_new : unsigned(11 downto 0) := (others => '0');
    signal s_lv    : unsigned(11 downto 0) := (others => '0');
    signal s_h1, s_h2 : unsigned(11 downto 0) := (others => '0');
    signal s_cfirst, s_cf1 : std_logic := '0';
    signal s_vsh   : unsigned(2 downto 0) := to_unsigned(6, 3);
    signal s_lum   : unsigned(7 downto 0) := (others => '0');
    signal s_dl    : signed(9 downto 0) := (others => '0');
    signal s_ca    : unsigned(9 downto 0) := (others => '0');
    signal s_cb1, s_cb : std_logic := '0';
    signal s_cp    : unsigned(7 downto 0) := (others => '0');
    signal s_csum  : unsigned(25 downto 0) := (others => '0');
    signal s_ccnt  : unsigned(18 downto 0) := (others => '0');
    signal z_mean  : unsigned(7 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- controls and the per-field sequencer
    ---------------------------------------------------------------------------
    signal s_g2 : unsigned(12 downto 0) := to_unsigned(0, 13);
    signal s_g3 : unsigned(12 downto 0) := to_unsigned(380 * 8, 13);
    signal s_g4 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g5 : unsigned(12 downto 0) := to_unsigned(450 * 8, 13);
    signal s_g6 : unsigned(12 downto 0) := to_unsigned(1023 * 8, 13);
    signal s_gp : unsigned(12 downto 0) := to_unsigned(260 * 8, 13);
    signal s_gm : unsigned(12 downto 0) := (others => '0');
    signal s_gd : signed(14 downto 0) := (others => '0');
    signal s_gr : unsigned(9 downto 0) := (others => '0');
    signal z_gp  : std_logic_vector(1 downto 0) := "00";
    signal z_gc  : unsigned(2 downto 0) := (others => '0');
    signal z_grun : std_logic := '0';

    signal c_m     : unsigned(2 downto 0) := (others => '0');
    signal c_cont, c_mir, c_wall, c_pal, c_osc : std_logic := '0';
    signal c_rev, c_alloy, c_lin : std_logic := '0';
    signal c_tk    : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal c_sk    : unsigned(1 downto 0) := (others => '0');
    signal z_first : std_logic := '1';
    signal c_clear : std_logic := '1';

    -- field serial multiply (18 x 18), slot k loads at zc = 64 + 24 k
    signal f_a   : unsigned(27 downto 0) := (others => '0');
    signal f_b   : unsigned(17 downto 0) := (others => '0');
    signal f_acc : unsigned(27 downto 0) := (others => '0');
    signal z_fa  : unsigned(17 downto 0) := (others => '0');
    signal z_fb  : unsigned(17 downto 0) := (others => '0');
    signal z_sel : unsigned(3 downto 0) := (others => '0');
    signal z_pre, z_ld : std_logic := '0';
    -- field serial divider: 17-bit numerator / 11-bit denominator
    signal v_num  : unsigned(16 downto 0) := (others => '0');
    signal v_den  : unsigned(10 downto 0) := (others => '1');
    signal v_rem  : unsigned(11 downto 0) := (others => '0');
    signal v_quo  : unsigned(16 downto 0) := (others => '0');
    signal v_cnt  : unsigned(4 downto 0) := (others => '0');

    -- per-field values
    signal z_e8   : unsigned(9 downto 0) := (others => '0');
    signal z_ei   : unsigned(1 downto 0) := (others => '0');
    signal z_ef   : unsigned(7 downto 0) := (others => '0');
    signal z_m2   : unsigned(16 downto 0) := to_unsigned(65536, 17);
    signal z_u8   : unsigned(10 downto 0) := (others => '0');
    signal z_fr   : unsigned(8 downto 0) := (others => '0');
    signal z_p0   : unsigned(7 downto 0) := (others => '0');
    signal z_k5e  : unsigned(9 downto 0) := to_unsigned(450, 10);
    signal z_v    : signed(10 downto 0) := (others => '0');
    signal z_swp : unsigned(15 downto 0) := (others => '0');
    signal c_cv8  : unsigned(12 downto 0) := to_unsigned(512, 13);
    signal c_cw   : unsigned(12 downto 0) := to_unsigned(512, 13);
    signal c_n    : unsigned(9 downto 0) := to_unsigned(446, 10);
    signal c_nm1  : unsigned(9 downto 0) := to_unsigned(445, 10);
    signal c_n8   : unsigned(17 downto 0) := to_unsigned(446 * 256, 18);
    signal c_ep   : unsigned(8 downto 0) := to_unsigned(231, 9);
    signal c_ku   : unsigned(10 downto 0) := to_unsigned(283, 11);
    signal c_vst  : unsigned(12 downto 0) := (others => '0');
    signal c_ti   : unsigned(2 downto 0) := (others => '0');
    signal c_tf   : unsigned(7 downto 0) := (others => '0');
    signal c_nseed : unsigned(7 downto 0) := to_unsigned(1, 8);
    signal c_q    : unsigned(7 downto 0) := (others => '0');
    signal c_k5e  : unsigned(9 downto 0) := to_unsigned(450, 10);
    signal c_flat : std_logic := '0';
    signal c_mk   : unsigned(7 downto 0) := (others => '0');        -- the camera's AC level: mean x K6
    signal c_k64  : unsigned(3 downto 0) := (others => '1');
    signal c_boot : std_logic := '1';
    signal p_wrap : std_logic := '0';
    signal c_c1, c_c3, c_c2 : unsigned(9 downto 0) := (others => '0');   -- renewal centres (Wall: one per chamber)
    signal z_bs   : integer range 0 to 7 := 0;
    signal c_sg   : signed(9 downto 0) := (others => '0');
    signal c_mm   : unsigned(9 downto 0) := to_unsigned(446, 10);
    signal c_cc   : unsigned(9 downto 0) := to_unsigned(223, 10);
    signal c_step : unsigned(17 downto 0) := (others => '0');
    signal c_m8   : unsigned(17 downto 0) := (others => '0');
    signal c_ncap : unsigned(9 downto 0) := to_unsigned(1, 10);
    signal c_kcap : std_logic := '0';
    signal c_lw   : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal c_cfl  : signed(14 downto 0) := (others => '0');       -- CW - 128 - LW
    signal c_hlim : unsigned(12 downto 0) := to_unsigned(512, 13);
    signal c_full : std_logic := '0';
    signal c_w1, c_w2 : unsigned(9 downto 0) := (others => '0');
    signal c_lcol : std_logic := '1';
    -- scroll state (carried between fields)
    signal f_ph   : unsigned(12 downto 0) := (others => '0');
    signal f_g0   : unsigned(15 downto 0) := (others => '0');
    signal f_t0   : unsigned(8 downto 0) := (others => '0');
    signal f_o0   : signed(18 downto 0) := (others => '0');
    signal f_ec   : unsigned(1 downto 0) := (others => '0');
    signal f_u0   : unsigned(16 downto 0) := (others => '0');
    signal p_k    : std_logic := '0';
    -- seed-rank sweep
    signal w_run  : std_logic_vector(2 downto 0) := "000";
    signal w_i    : unsigned(10 downto 0) := (others => '0');
    signal w_p    : unsigned(17 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- line engine (computes the next line in the blank before it)
    ---------------------------------------------------------------------------
    signal e_st   : unsigned(5 downto 0) := (others => '0');
    signal e_l0   : std_logic := '0';
    signal e_zk   : std_logic := '0';
    signal e_yacc : unsigned(13 downto 0) := (others => '0');
    signal e_new  : std_logic := '0';
    signal e_rc   : unsigned(1 downto 0) := (others => '0');
    signal e_par  : std_logic := '0';
    signal e_t    : unsigned(8 downto 0) := (others => '0');
    signal e_g    : unsigned(15 downto 0) := (others => '0');
    signal e_o    : signed(18 downto 0) := (others => '0');
    signal e_ec   : unsigned(1 downto 0) := (others => '0');
    signal e_u    : unsigned(16 downto 0) := (others => '0');
    signal e_c0   : unsigned(9 downto 0) := (others => '0');
    signal e_r0   : unsigned(13 downto 0) := (others => '0');
    signal e_pa, e_pb : unsigned(9 downto 0) := (others => '0');
    signal e_ma   : unsigned(21 downto 0) := (others => '0');
    signal e_mb   : unsigned(15 downto 0) := (others => '0');
    signal e_macc : unsigned(21 downto 0) := (others => '0');
    signal e_ev   : std_logic_vector(1 downto 0) := "00";
    signal n_hg   : unsigned(15 downto 0) := (others => '0');
    -- the current line's values
    signal l_gen, l_copy, l_cap, l_hl, l_tz, l_wr : std_logic := '0';
    signal rd_par, rd_copy : std_logic := '0';
    signal l_par  : std_logic := '0';
    signal l_t0, l_t1, l_t2 : unsigned(9 downto 0) := (others => '0');
    signal l_ulo  : unsigned(7 downto 0) := (others => '0');
    signal l_uhi  : unsigned(8 downto 0) := (others => '0');
    signal l_fc, l_ec : unsigned(1 downto 0) := (others => '0');
    signal l_hg, l_g : unsigned(15 downto 0) := (others => '0');
    signal l_r0   : unsigned(13 downto 0) := to_unsigned(512, 14);

    ---------------------------------------------------------------------------
    -- cell DDA (stage 1) and the pixel pipeline
    ---------------------------------------------------------------------------
    signal d1_k, d1_kp : unsigned(9 downto 0) := (others => '0');
    signal c_nm2, c_hf : unsigned(9 downto 0) := (others => '0');
    signal d1_ri  : unsigned(13 downto 0) := (others => '0');
    signal d1_bnd, d1_ev, d1_first, d1_pev : std_logic := '0';
    signal d1_lam : unsigned(8 downto 0) := (others => '0');

    signal q2_fk  : unsigned(9 downto 0) := (others => '0');
    signal q2_rt, q2_k0, q2_kl, q2_ev, q2_pev, q2_first, q2_cfl, q2_cb, q2_stz, q2_wcol : std_logic := '0';
    signal q2_cp  : unsigned(3 downto 0) := (others => '0');
    signal q2_l4  : unsigned(3 downto 0) := (others => '0');
    signal q3_pw  : std_logic_vector(5 downto 0) := "001111";
    signal q3_a1  : unsigned(15 downto 0) := (others => '0');
    signal q3_ds  : signed(10 downto 0) := (others => '0');
    signal q2_lo, q2_hi : std_logic := '0';
    signal q3_cp  : unsigned(3 downto 0) := (others => '0');
    signal q3_fk  : unsigned(9 downto 0) := (others => '0');
    signal q3_rt, q3_k0, q3_kl, q3_ev, q3_pev, q3_first, q3_cfl, q3_cb, q3_wcol : std_logic := '0';
    signal q3_l4  : unsigned(3 downto 0) := (others => '0');
    signal w_c, w_r : std_logic_vector(5 downto 0) := "001111";

    -- carried per pixel (each array only as far as its last use)
    type t_a2a  is array (4 to 8) of unsigned(1 downto 0);
    type t_w6a  is array (4 to 13) of std_logic_vector(5 downto 0);   -- used: 4 .. 7 and 12, 13
    type t_u10a is array (4 to 7) of unsigned(9 downto 0);
    type t_s7   is array (4 to 7) of std_logic;
    type t_s13  is array (4 to 13) of std_logic;
    type t_s15  is array (4 to 15) of std_logic;
    signal p_l, p_r : t_a2a := (others => "00");
    signal p_c   : t_w6a := (others => "001111");
    signal p_fk  : t_u10a := (others => (others => '0'));
    signal p_rt, p_wcol : t_s7 := (others => '0');
    signal p_dec, p_pol : t_s13 := (others => '0');
    type t_cpa  is array (4 to 6) of unsigned(3 downto 0);
    signal p7_cd : unsigned(7 downto 0) := (others => '0');
    signal p_cp  : t_cpa := (others => (others => '0'));
    signal p_cb  : t_s7 := (others => '0');
    signal p_ev, p_first, p_cfl : t_s15 := (others => '0');
    signal p14_ca, p15_ca : unsigned(1 downto 0) := (others => '0');
    signal p4_a2 : unsigned(15 downto 0) := (others => '0');
    signal p4_dab : unsigned(9 downto 0) := (others => '0');
    signal p5_a3 : unsigned(15 downto 0) := (others => '0');
    signal p5_dab, p5_dw : unsigned(10 downto 0) := (others => '0');
    signal p6_a4 : unsigned(15 downto 0) := (others => '0');
    signal p6_dd : unsigned(10 downto 0) := (others => '0');
    signal p7_h1, p7_h2 : unsigned(7 downto 0) := (others => '0');
    signal p7_fr, p8_fr, p9_fr, p10_fr, p11_fr, p7_fe, p8_fe, p9_fe, p10_fe, p11_fe : std_logic := '0';
    signal p7_fg : unsigned(15 downto 0) := (others => '0');
    signal p8_sel : unsigned(2 downto 0) := (others => '0');
    signal p8_nb  : unsigned(5 downto 0) := (others => '0');
    signal p8_rn  : std_logic := '0';
    signal p8_rv  : unsigned(1 downto 0) := (others => '0');
    signal p9_rn, p10_rn, p11_rn, p12_rn : std_logic := '0';
    signal p9_rv, p10_rv, p11_rv, p12_rv : unsigned(1 downto 0) := (others => '0');
    signal p10_rk, p11_rk : unsigned(7 downto 0) := (others => '0');
    signal p11_ru : unsigned(1 downto 0) := (others => '0');
    signal p11_ph : unsigned(7 downto 0) := (others => '0');
    signal p12_ar : unsigned(1 downto 0) := (others => '0');
    signal p12_fi : std_logic := '0';
    signal p12_sv : unsigned(1 downto 0) := (others => '0');
    signal p13_a  : unsigned(1 downto 0) := (others => '0');
    signal p14_w  : std_logic_vector(7 downto 0) := "00011110";
    signal p14_wl : std_logic_vector(7 downto 0) := "00011110";
    signal p15_w, p15_wl : std_logic_vector(7 downto 0) := "00011110";
    -- the cell index replayed at stage 12 (the cur-row read and the write-back address)
    signal r12_k, r13_k, r14_k : unsigned(9 downto 0) := (others => '0');
    signal l_c0 : unsigned(9 downto 0) := (others => '0');
    signal c14_q  : std_logic_vector(7 downto 0) := "00011110";
    signal h_wc, h_wl : std_logic_vector(7 downto 0) := "00011110";
    -- display
    signal p16_cs, p16_csl, p16_csa : unsigned(1 downto 0) := (others => '0');
    signal p16_ev, p16_eh, p16_dead, p16_dec, p16_dz : std_logic := '0';
    signal p16_pa, p16_pb : unsigned(17 downto 0) := (others => '0');
    signal p17_cs, p17_nb : unsigned(1 downto 0) := (others => '0');
    signal p17_ev, p17_eh : std_logic := '0';
    signal p17_ai : unsigned(3 downto 0) := (others => '0');
    signal p17_dec, p17_dz : std_logic := '0';
    signal c_gd   : unsigned(13 downto 0) := (others => '1');
    signal p20_y, p20_u, p20_v : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal p21_y, p21_u, p21_v : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal p21_dy : signed(10 downto 0) := (others => '0');
    signal p22_a, p22_b : signed(15 downto 0) := (others => '0');
    signal p22_y, p22_u, p22_v : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal p23_p  : signed(15 downto 0) := (others => '0');
    signal p23_y, p23_u, p23_v : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y24, s_u24, s_v24 : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- output conditioning
    signal s_bau, s_bav, s_baud, s_bavd : unsigned(12 downto 0) := to_unsigned(4096, 13);
    signal s_bah  : std_logic_vector(7 downto 0) := (others => '0');
    type t_yd is array (0 to 5) of unsigned(9 downto 0);
    signal s_yd   : t_yd := (others => to_unsigned(64, 10));
    signal s_y26, s_u26, s_v26 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y27, s_u27, s_v27 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y28, s_u28, s_v28 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y29 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u29, s_v29 : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- s_gav_sr(k) = generated avid of the stage-(k+2) pixel (taps 0, 1 and 13 .. 31 in fabric, 12 from a ring)
    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_gav_sr : t_bit_shift := (others => '0');

begin

    ---------------------------------------------------------------------------
    -- Memories (one write statement each, registered reads)
    ---------------------------------------------------------------------------
    p_b0 : process(clk)
    begin
        if rising_edge(clk) then
            b0_q <= bank0(to_integer(b0_ra));
            if b0_we = '1' then bank0(to_integer(bw_a)) <= bw_d; end if;
        end if;
    end process p_b0;
    p_b1 : process(clk)
    begin
        if rising_edge(clk) then
            b1_q <= bank1(to_integer(b1_ra));
            if b1_we = '1' then bank1(to_integer(bw_a)) <= bw_d; end if;
        end if;
    end process p_b1;
    p_st : process(clk)
    begin
        if rising_edge(clk) then
            st_q <= st(to_integer(st_ra));
            if st_we = '1' then st(to_integer(st_wa)) <= st_wd; end if;
        end if;
    end process p_st;
    p_rk : process(clk)
    begin
        if rising_edge(clk) then
            rk_q <= rkr(to_integer(rk_ra));
            if rk_we = '1' then rkr(to_integer(rk_wa)) <= rk_wd; end if;
        end if;
    end process p_rk;
    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            ru_q <= C_AU_RULE(to_integer(ru_a));
            pa_q <= C_AU_PAL(to_integer(pa_a));
            ex_q <= C_AU_EXP2(to_integer(ex_a));
        end if;
    end process p_rom;
    p_lb : process(clk)
    begin
        if rising_edge(clk) then
            s_lb_q <= lb(to_integer(s_lb_ra));
            if s_lb_we = '1' then lb(to_integer(s_lb_wa)) <= s_lb_wd; end if;
        end if;
    end process p_lb;
    p_dl : process(clk)
    begin
        if rising_edge(clk) then
            s_dp <= s_dp + 1; s_dr <= s_dr + 1;
            s_qa <= da(to_integer(s_dr));
            da(to_integer(s_dp)) <= "000000000000" & std_logic_vector(s_u24) & std_logic_vector(s_v24);
            s_fa <= s_qa;                       -- = the box input 8 pixels back
        end if;
    end process p_dl;
    p_ar : process(clk)
    begin
        if rising_edge(clk) then
            a_q <= ar(to_integer(a_rp));
            ar(to_integer(y_wp)) <= '0' & g_avid;
            a_rp <= y_wp - 10;                  -- read back as s_gav_sr(12)
        end if;
    end process p_ar;
    p_lr : process(clk)
    begin
        if rising_edge(clk) then
            l_q <= lr(to_integer(l_rp));
            lr(to_integer(y_wp)) <= "0000" & std_logic_vector(q3_l4);
            l_rp <= y_wp - 16;                  -- l_q = the stage-21 pixel's lam4
        end if;
    end process p_lr;
    p_cr : process(clk)
    begin
        if rising_edge(clk) then
            cr_q <= cr(to_integer(cr_rp));
            cr(to_integer(y_wp)) <= "0000000" & p_c(4) & p_ev(4) & p_first(4) & p_cfl(4);
            cr_rp <= y_wp - 5;                  -- cr_q = the stage-11 pixel's {p_c, ev, first, cfl}
        end if;
    end process p_cr;
    p_yr : process(clk)
    begin
        if rising_edge(clk) then
            y_q <= yr(to_integer(y_rp));
            yr(to_integer(y_wp)) <= '0' & data_in.field_n & data_in.vsync_n & data_in.hsync_n;
            y_wp <= y_wp + 1;
            y_rp <= y_wp - (C_LAT - 2);
        end if;
    end process p_yr;

    ---------------------------------------------------------------------------
    -- Controls, vblank zone, per-field sequencer (one small operation per zone clock)
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_k1  : unsigned(9 downto 0);
        variable v_m   : unsigned(2 downto 0);
        variable v_e   : unsigned(11 downto 0);
        variable v_t   : signed(19 downto 0);
        variable v_x   : unsigned(13 downto 0);
        variable v_s   : signed(15 downto 0);
        variable v_dd  : signed(11 downto 0);
        variable v_ns  : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            s_ys  <= f_vstep_y(s_tid);
            s_cls <= f_cls(s_tid);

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

            -- width: source avid pixels per line, max over the field
            s_avq <= data_in.avid;
            if data_in.avid = '1' then
                s_hcnt <= s_hcnt + 1;
            elsif s_avq = '1' then
                if s_hcnt > s_wmax then s_wmax <= s_hcnt; end if;
                s_hcnt <= (others => '0');
            end if;
            g_wm1 <= s_w - 1;

            if s_zgo = '1' then
                s_w <= s_wmax; s_wmax <= (others => '0');
                c_cont <= registers_in(6)(0);
                c_mir  <= registers_in(6)(1);
                c_wall <= registers_in(6)(2);
                c_pal  <= registers_in(6)(3);
                c_osc  <= registers_in(6)(4);
                -- K1 Mode: a new zone latches when the knob sits >= 8 counts inside it, or at either end
                v_k1 := unsigned(registers_in(0));
                v_m  := v_k1(9 downto 7);
                if v_k1 < 8 or v_k1 > 1015 or (v_k1(6 downto 0) >= 8 and v_k1(6 downto 0) < 120) then
                    if v_m /= c_m then c_m <= v_m; z_first <= '1'; end if;
                end if;
                z_swp <= z_swp + 47;
                s_ot  <= s_ot + 1;
                case to_integer(s_cls) is
                    when 2      => s_oxs <= to_unsigned(137, 9); c_lw <= to_unsigned(256, 10);
                    when 1      => s_oxs <= to_unsigned(102, 9); c_lw <= to_unsigned(341, 10);
                    when others => s_oxs <= to_unsigned(68, 9);  c_lw <= to_unsigned(512, 10);
                end case;
                if s_cls /= 2 then s_vsh <= to_unsigned(4, 3);
                elsif s_tid = "0000" or s_tid = "1000" then s_vsh <= to_unsigned(2, 3);
                else s_vsh <= to_unsigned(3, 3); end if;
            end if;
            s_oys <= f_oys(s_tid);
            -- the horizontal contour line: two scan lines (one field line when interlaced)
            case to_integer(unsigned(s_tid)) is
                when 0 | 8 | 1 | 2 | 10 => c_hlim <= resize(s_ys, 13);
                when others             => c_hlim <= shift_left(resize(s_ys, 13), 1);
            end case;
            -- rows too short for a two-line contour and a two-line gap draw the contour over the whole row
            if c_cv8 < shift_left(c_hlim, 1) then c_full <= '1'; else c_full <= '0'; end if;
            c_rev   <= '0'; if c_m = 3 then c_rev <= '1'; end if;
            c_alloy <= '0'; if c_m = 7 then c_alloy <= '1'; end if;
            c_lin   <= '0'; if c_m = 4 then c_lin <= '1'; end if;
            c_lcol  <= '0'; if c_m = 0 or c_m = 4 or c_m = 7 then c_lcol <= '1'; end if;
            c_tk <= f_tk(c_m);
            c_sk <= f_sk(c_m);

            -- shared glide (1/8 of the gap per field, +-2 deadband), four clocks per channel
            if s_zgo = '1' then
                z_gp <= "00"; z_gc <= "000"; z_grun <= '1';
            elsif z_grun = '1' then
                case z_gp is
                    when "00" =>
                        case to_integer(z_gc) is
                            when 0      => s_gm <= s_g2; s_gr <= unsigned(registers_in(1));
                            when 1      => s_gm <= s_g3; s_gr <= unsigned(registers_in(2));
                            when 2      => s_gm <= s_g4; s_gr <= unsigned(registers_in(3));
                            when 3      => s_gm <= s_g5; s_gr <= unsigned(registers_in(4));
                            when 4      => s_gm <= s_g6; s_gr <= unsigned(registers_in(5));
                            when others => s_gm <= s_gp; s_gr <= unsigned(registers_in(7));
                        end case;
                        z_gp <= "11";
                    when "11" =>
                        s_gd <= signed(resize(s_gr & "000", 15)) - signed(resize(s_gm, 15));
                        z_gp <= "01";
                    when "01" =>
                        if s_gd > 16 or s_gd < -16 then s_gd <= shift_right(s_gd, 3); else s_gd <= (others => '0'); end if;
                        z_gp <= "10";
                    when others =>
                        case to_integer(z_gc) is
                            when 0      => s_g2 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when 1      => s_g3 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when 2      => s_g4 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when 3      => s_g5 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when 4      => s_g6 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when others => s_gp <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                        end case;
                        z_gp <= "00";
                        if z_gc = 5 then z_grun <= '0'; end if;
                        z_gc <= z_gc + 1;
                end case;
            end if;

            -- serial multiply slots: slot k loads at zc = 64 + 24 k, 18 iterations, result from load + 19.
            -- The slot number is decoded at load - 2, the operands pre-muxed at load - 1.
            z_pre <= '0';
            if s_zone = '1' and s_zc >= 62 and s_zc <= 62 + 24 * 11 and s_zc(2 downto 0) = "110" then
                case to_integer(s_zc) is
                    when 62  => z_sel <= to_unsigned(0, 4);  z_pre <= '1';
                    when 86  => z_sel <= to_unsigned(1, 4);  z_pre <= '1';
                    when 110 => z_sel <= to_unsigned(2, 4);  z_pre <= '1';
                    when 134 => z_sel <= to_unsigned(3, 4);  z_pre <= '1';
                    when 158 => z_sel <= to_unsigned(4, 4);  z_pre <= '1';
                    when 182 => z_sel <= to_unsigned(5, 4);  z_pre <= '1';
                    when 206 => z_sel <= to_unsigned(6, 4);  z_pre <= '1';
                    when 230 => z_sel <= to_unsigned(7, 4);  z_pre <= '1';
                    when 254 => z_sel <= to_unsigned(8, 4);  z_pre <= '1';
                    when 278 => z_sel <= to_unsigned(9, 4);  z_pre <= '1';
                    when 302 => z_sel <= to_unsigned(10, 4); z_pre <= '1';
                    when others => null;
                end case;
            end if;
            z_ld <= z_pre;
            if z_pre = '1' then
                case to_integer(z_sel) is
                    when 0  =>                                                                        -- N
                        if s_cls = 2 then z_fa <= to_unsigned(720, 18); else z_fa <= to_unsigned(960, 18); end if;
                        z_fb <= resize(z_m2, 18);
                    when 1  => z_fa <= resize(c_cv8, 18);         z_fb <= to_unsigned(682, 18);    -- CW at 720p
                    when 2  => z_fa <= resize(c_cv8, 18);         z_fb <= to_unsigned(102, 18);    -- scroll step
                    when 3  => z_fa <= resize(s_g2(12 downto 3), 18); z_fb <= to_unsigned(897, 18); -- K2 position
                    when 4  => z_fa <= resize(z_fr, 18);          z_fb <= to_unsigned(643, 18);    -- plateau ramp
                    when 5  => z_fa <= resize(c_n, 18);           z_fb <= to_unsigned(341, 18);    -- wall columns
                    when 6  => z_fa <= resize(c_n(9 downto 2), 18); z_fb <= resize(z_p0, 18);      -- seeds
                    when 9  => z_fa <= resize(c_mm, 18);          z_fb <= to_unsigned(158, 18);    -- golden step
                    when others => z_fa <= resize(f_t0, 18);      z_fb <= resize(c_ku, 18);        -- u0
                end case;
            end if;
            if z_ld = '1' then
                f_acc <= (others => '0');
                f_a <= resize(z_fa, 28); f_b <= z_fb;
            else
                if f_b(0) = '1' then f_acc <= f_acc + f_a; end if;
                f_a <= f_a(26 downto 0) & '0';
                f_b <= '0' & f_b(17 downto 1);
            end if;

            -- serial divider (restoring, 17 quotient bits): start by loading v_cnt = 17
            if v_cnt /= 0 then
                if (v_rem(10 downto 0) & v_num(16)) >= ('0' & v_den) then
                    v_rem <= (v_rem(10 downto 0) & v_num(16)) - ('0' & v_den);
                    v_quo <= v_quo(15 downto 0) & '1';
                else
                    v_rem <= v_rem(10 downto 0) & v_num(16);
                    v_quo <= v_quo(15 downto 0) & '0';
                end if;
                v_num <= v_num(15 downto 0) & '0';
                v_cnt <= v_cnt - 1;
            end if;

            if s_zone = '1' then
                case to_integer(s_zc) is
                    -- last field's scroll (the stored row advanced if the last field captured)
                    when 40 =>
                        if p_k = '1' then c_ncap <= c_n; end if;            -- the stored row holds that field's N cells
                        if p_wrap = '1' then c_boot <= '0'; end if;         -- the start-up seeding ends with the first epoch
                    -- cell size: e8 = 3 k3 / 4 (Q8 octaves), floored at the mode's smallest cell
                    when 42 =>
                        v_e := resize(s_g3(12 downto 3), 12) + shift_left(resize(s_g3(12 downto 3), 12), 1);
                        z_e8 <= v_e(11 downto 2);
                    when 43 =>
                        if z_e8 < f_emin(s_tid) then z_e8 <= f_emin(s_tid); end if;
                    when 44 =>
                        z_ei <= z_e8(9 downto 8); z_ef <= z_e8(7 downto 0);
                        ex_a <= z_e8(7 downto 0);
                    when 45 =>
                        ex_a <= to_unsigned(0, 8) - z_ef;              -- 256 - ef (mod 256)
                    when 46 =>                                                 -- cv8 = (2^(ef/256) << ei) >> 6
                        case to_integer(z_ei) is
                            when 0      => c_cv8 <= resize(unsigned(ex_q(15 downto 6)), 13);
                            when 1      => c_cv8 <= resize(unsigned(ex_q(15 downto 5)), 13);
                            when others => c_cv8 <= resize(unsigned(ex_q(15 downto 4)), 13);
                        end case;
                    when 47 =>
                        if z_ef = 0 then z_m2 <= to_unsigned(65536, 17); else z_m2 <= resize(unsigned(ex_q), 17); end if;
                    -- K2: (k2 x 897) >> 9 -> rule ti, position f in the eighth
                    -- P12 interpolation inputs; K5 breathing; skew
                    when 50 =>
                        z_p0 <= unsigned(C_AU_P25(to_integer(s_gp(12 downto 7))));
                        z_v <= signed(resize(s_g4(12 downto 3), 11)) - to_signed(512, 11);
                    when 51 =>
                        if z_v >= -8 and z_v <= 8 then z_v <= (others => '0');
                        elsif z_v > 0 then z_v <= z_v - 8;
                        else z_v <= z_v + 8; end if;
                    when 52 =>
                        v_s := f_tri(z_swp);
                        c_sg <= resize(shift_right(z_v, 1), 10) + resize(shift_right(v_s, 10), 10);

                    -- captures (slot k result at load + 20 = 84 + 24 k)
                    when 84 =>                                                 -- N
                        case to_integer(z_ei) is
                            when 0      => c_n <= f_acc(25 downto 16);
                            when 1      => c_n <= resize(f_acc(26 downto 17), 10);
                            when others => c_n <= resize(f_acc(27 downto 18), 10);
                        end case;
                    when 85 =>
                        c_ep <= resize(c_n(9 downto 1), 9) + 8;
                        c_n8 <= c_n & x"00";
                        c_nm1 <= c_n - 1;
                        c_nm2 <= c_n - 2;
                        c_hf  <= '0' & c_n(9 downto 1) - ("000000000" & not c_n(0));
                        if c_mir = '1' then c_mm <= resize(c_n(9 downto 1), 10) + ("000000000" & c_n(0));
                        else c_mm <= c_n; end if;
                    when 86 =>                                                 -- KU = 65536 / EP
                        v_num <= '1' & x"0000"; v_den <= resize(c_ep, 11); v_rem <= (others => '0'); v_cnt <= to_unsigned(17, 5);
                        c_cc <= '0' & c_mm(9 downto 1);
                        c_m8 <= c_mm & x"00";
                    when 87 =>
                        if f_t0 >= c_ep then f_t0 <= (others => '0'); end if;
                        if f_ph >= c_cv8 then f_ph <= (others => '0'); end if;
                        if f_o0 >= signed(resize(c_n8, 19)) then f_o0 <= f_o0 - signed(resize(c_n8, 19)); end if;
                    when 88 =>
                        if f_o0 >= signed(resize(c_n8, 19)) then f_o0 <= f_o0 - signed(resize(c_n8, 19)); end if;
                        c_clear <= z_first;
                        if z_first = '1' then f_t0 <= c_ep - 1; c_boot <= '1'; end if;
                        z_first <= '0';

                    when 109 =>
                        c_cfl <= signed(resize(c_cw, 15)) - 128 - signed(resize(c_lw, 15));
                    when 108 =>                                                -- CW
                        case to_integer(s_cls) is
                            when 0      => c_cw <= c_cv8;
                            when 1      => c_cw <= f_acc(22 downto 10);
                            when others => c_cw <= '0' & c_cv8(12 downto 1);
                        end case;
                    when 110 => c_ku <= v_quo(10 downto 0);
                    when 112 =>                                                -- camera mean = sum / cells
                        v_num <= s_csum(25 downto 9); v_rem <= (others => '0'); v_cnt <= to_unsigned(17, 5);
                        if s_ccnt(18 downto 9) = 0 then v_den <= to_unsigned(1, 11); else v_den <= resize(s_ccnt(18 downto 9), 11); end if;

                    when 132 =>                                                -- scroll step, capture flag
                        c_vst <= f_acc(20 downto 8);
                    when 133 =>
                        if ('0' & f_ph) + ('0' & c_vst) >= ('0' & c_cv8) then c_kcap <= '1'; else c_kcap <= '0'; end if;
                    when 134 =>
                        if v_quo > 255 then z_mean <= (others => '1'); else z_mean <= v_quo(7 downto 0); end if;
                    when 156 =>                                                -- K2
                        z_u8 <= f_acc(19 downto 9);
                    when 157 =>
                        if z_u8(7 downto 0) > 77 then z_fr <= resize(z_u8(7 downto 0) - 77, 9); else z_fr <= (others => '0'); end if;
                    when 180 =>
                        if c_lin = '1' then
                            c_ti <= (others => '0');
                            c_tf <= to_unsigned(184, 8) + resize(s_g2(12 downto 7), 8);
                        elsif z_u8(10 downto 8) = 7 then
                            c_ti <= to_unsigned(7, 3); c_tf <= (others => '0');
                        elsif z_u8(7 downto 0) >= 179 then
                            c_ti <= z_u8(10 downto 8) + 1; c_tf <= (others => '0');
                        else
                            c_ti <= z_u8(10 downto 8);
                            if f_acc(17 downto 8) > 255 then c_tf <= (others => '1'); else c_tf <= f_acc(15 downto 8); end if;
                        end if;
                    when 204 =>                                                -- wall columns at the thirds
                        c_w1 <= f_acc(19 downto 10);
                    when 205 =>
                        c_w2 <= c_nm1 - c_w1;
                        c_c1 <= '0' & c_w1(9 downto 1);
                        if c_wall = '0' then c_c2 <= c_cc;
                        elsif c_mir = '1' then c_c2 <= '0' & c_nm1(9 downto 1);
                        else c_c2 <= '0' & c_n(9 downto 1); end if;
                    when 206 =>
                        c_c3 <= c_nm1 - c_c1;
                        z_bs <= C_AU_BASE(to_integer(c_m & c_ti));
                    when 228 =>                                                -- seeds = 1 + (N/4 x P) >> 8 + N >> base
                        v_ns := resize(f_acc(15 downto 8), 11) + 1;
                        case z_bs is
                            when 2      => v_ns := v_ns + resize(c_n(9 downto 2), 11);
                            when 3      => v_ns := v_ns + resize(c_n(9 downto 3), 11);
                            when 4      => v_ns := v_ns + resize(c_n(9 downto 4), 11);
                            when 5      => v_ns := v_ns + resize(c_n(9 downto 5), 11);
                            when 6      => v_ns := v_ns + resize(c_n(9 downto 6), 11);
                            when others => null;
                        end case;
                        if v_ns > 255 then c_nseed <= (others => '1'); else c_nseed <= v_ns(7 downto 0); end if;
                        if s_gp(12 downto 3) > 767 then
                            if s_gp(12 downto 3) - 767 > 255 then c_q <= (others => '1');
                            else c_q <= resize(s_gp(12 downto 3) - 767, 8); end if;
                        else
                            c_q <= (others => '0');
                        end if;
                    when 252 =>                                                -- K5 (glided)
                        z_k5e <= s_g5(12 downto 3);
                    when 253 =>
                        c_k5e <= z_k5e;
                        if z_k5e < 16 then c_flat <= '1'; else c_flat <= '0'; end if;
                        v_num <= '0' & x"4000";
                        if z_k5e < 16 then v_den <= to_unsigned(16, 11); else v_den <= resize(z_k5e, 11); end if;
                        v_rem <= (others => '0'); v_cnt <= to_unsigned(17, 5);
                    when 276 =>                                                -- camera AC level, K6 depth
                        c_mk <= z_mean; c_k64 <= s_g6(12 downto 9);
                        if v_quo(16 downto 8) /= 0 then c_gd <= (others => '1'); else c_gd <= v_quo(7 downto 0) & "000000"; end if;
                    when 300 =>                                                -- golden step (Q8 cells)
                        c_step <= f_acc(17 downto 0);
                    when 324 =>                                                -- u0 = t0 x KU
                        f_u0 <= f_acc(16 downto 0);
                        p_k <= c_kcap;
                    -- after the line-0 kick has taken this field's values: the scroll for the next field
                    when 2010 =>
                        if c_kcap = '1' then
                            f_g0 <= f_g0 + 1;
                            f_t0 <= f_t0 + 1;
                            f_o0 <= f_o0 - resize(c_sg, 19);
                            f_ph <= f_ph + c_vst - c_cv8;
                        else
                            f_ph <= f_ph + c_vst;
                        end if;
                    when 2011 =>
                        p_wrap <= '0';
                        if c_kcap = '1' and f_t0 >= c_ep then f_t0 <= (others => '0'); f_ec <= f_ec + 1; p_wrap <= '1'; end if;
                        if f_o0 < 0 then f_o0 <= f_o0 + signed(resize(c_n8, 19));
                        elsif f_o0 >= signed(resize(c_n8, 19)) then f_o0 <= f_o0 - signed(resize(c_n8, 19)); end if;
                    when others => null;
                end case;
            end if;

            s_gav_sr(0) <= g_avid; s_gav_sr(1) <= s_gav_sr(0);
            s_gav_sr(12) <= a_q(0);
            for i in 13 to C_LAT - 1 loop s_gav_sr(i) <= s_gav_sr(i - 1); end loop;
        end if;
    end process p_ctrl;

    ---------------------------------------------------------------------------
    -- Seed-rank sweep (zone, after the sequencer): clear all ranks to 255, walk the golden sequence forward 255 steps
    -- from the centre (mirror: the half ring, so the first seed sits at the quarter point), then back, writing rank i
    -- at position P_i, so the smallest rank wins where the sequence revisits a cell.
    ---------------------------------------------------------------------------
    p_sweep : process(clk)
        variable v_p : unsigned(18 downto 0);
    begin
        if rising_edge(clk) then
            rk_we <= '0';
            if s_zone = '1' and s_zc = 400 then
                w_run <= "001"; w_i <= (others => '0');
            elsif w_run = "001" then                                   -- clear
                rk_we <= '1'; rk_wa <= w_i(9 downto 0); rk_wd <= x"FF";
                if w_i = 1023 then w_run <= "010"; w_i <= (others => '0'); w_p <= '0' & c_m8(17 downto 1);
                else w_i <= w_i + 1; end if;
            elsif w_run = "010" then                                   -- forward to P_255
                v_p := ('0' & w_p) + ('0' & c_step);
                if v_p >= ('0' & c_m8) then v_p := v_p - ('0' & c_m8); end if;
                w_p <= v_p(17 downto 0);
                if w_i = 254 then w_run <= "011"; w_i <= to_unsigned(255, 11);
                else w_i <= w_i + 1; end if;
            elsif w_run = "011" then                                   -- back: write rank i at P_i
                rk_we <= '1'; rk_wa <= w_p(17 downto 8); rk_wd <= std_logic_vector(w_i(7 downto 0));
                v_p := ('0' & w_p) - ('0' & c_step);
                if v_p(18) = '1' then v_p := v_p + ('0' & c_m8); end if;
                w_p <= v_p(17 downto 0);
                if w_i = 0 then w_run <= "000"; else w_i <= w_i - 1; end if;
            end if;
        end if;
    end process p_sweep;

    ---------------------------------------------------------------------------
    -- Generated avid (parity-locked start 3/4 clocks after the source's avid rise, field-latched width)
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
                g_cnt  <= (others => '0');
            elsif g_avid = '1' then
                g_cnt <= g_cnt + 1;
                if g_cnt = g_wm1 or g_hsr = '1' then g_avid <= '0'; end if;
            end if;
        end if;
    end process p_gavid;
    g_start <= '1' when (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') else '0';

    ---------------------------------------------------------------------------
    -- Source side: Osc (two slow lobes) or camera luma ((Y >> 2) - 16), averaged over 8-pixel cells, slewed down the
    -- screen (one pole per line; the first line of a field loads), then across by two one-pole filters (1/16 per px)
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_s : unsigned(7 downto 0);
        variable v_d : signed(12 downto 0);
        variable v_e : signed(12 downto 0);
        variable v_cp : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            if data_in.avid = '1' then
                s_ox <= s_ox + s_oxs;
            elsif s_avq = '1' then
                s_ox <= shift_left(resize(s_ot, 16), 7);
                s_oy <= s_oy + s_oys;
            end if;
            if s_zone = '1' then s_oy <= shift_left(resize(s_ot, 16), 6) + shift_left(resize(s_ot, 16), 5); end if;
            v_s := resize(f_tri7(s_ox(15 downto 8)), 8) + resize(f_tri7(s_oy(15 downto 8)), 8);
            s_osum <= v_s - shift_right(v_s, 3);
            -- 1: sample
            if c_osc = '1' then
                s_lin <= s_osum;
            else
                v_l := unsigned(data_in.y(9 downto 2));
                if v_l > 16 then s_lin <= v_l - 16; else s_lin <= (others => '0'); end if;
            end if;
            s_lav   <= data_in.avid;
            s_lc    <= s_wcol(2 downto 0);
            s_lcell <= s_wcol(10 downto 3);
            if data_in.avid = '1' then
                s_wcol  <= s_wcol + 1;
                s_lb_ra <= s_wcol(10 downto 3) + 1;
            else
                s_wcol  <= (others => '0');
                s_lb_ra <= (others => '0');
            end if;
            if s_zone = '1' then s_cfirst <= '1';
            elsif s_lav = '1' and data_in.avid = '0' then s_cfirst <= '0'; end if;
            -- 2: sum eight; at the eighth take the cell's state (read a cell ahead) for the update
            s_f1 <= '0';
            if s_lav = '0' then
                s_cur <= unsigned(s_lb_q(11 downto 0));
            else
                if s_lc = 0 then s_acc <= resize(s_lin, 11); else s_acc <= s_acc + s_lin; end if;
                if s_lc = 7 then
                    s_sum8  <= s_acc + s_lin;
                    s_old   <= s_cur;
                    s_cur   <= unsigned(s_lb_q(11 downto 0));
                    s_fcell <= s_lcell;
                    s_f1    <= '1';
                end if;
            end if;
            s_cf1 <= s_cfirst;
            -- 3: state += (cell average x 16 - state) >> vsh  (the first line of the field loads)
            v_d := signed(resize(s_sum8 & '0', 13)) - signed(resize(s_old, 13));
            case to_integer(s_vsh) is
                when 2      => v_d := signed(resize(s_old, 13)) + shift_right(v_d, 2);
                when 3      => v_d := signed(resize(s_old, 13)) + shift_right(v_d, 3);
                when others => v_d := signed(resize(s_old, 13)) + shift_right(v_d, 4);
            end case;
            if s_cf1 = '1' then s_new <= s_sum8 & '0'; else s_new <= unsigned(v_d(11 downto 0)); end if;
            s_wcell <= s_fcell;
            s_f2    <= s_f1;
            -- 4: write
            s_lb_we <= s_f2;
            s_lb_wa <= s_wcell;
            s_lb_wd <= "0000" & std_logic_vector(s_new);
            -- the field mean of the cell states (for the AC-coupled camera threshold)
            if s_zone = '1' and s_zc = 136 then
                s_csum <= (others => '0'); s_ccnt <= (others => '0');
            elsif s_f2 = '1' then
                s_csum <= s_csum + resize(s_new(11 downto 4), 26); s_ccnt <= s_ccnt + 1;
            end if;
            -- pixel side: the line above's state, two slews across
            if s_cfirst = '1' then s_lv <= s_sum8 & '0'; else s_lv <= unsigned(s_lb_q(11 downto 0)); end if;
            v_e  := signed(resize(s_lv, 13)) - signed(resize(s_h1, 13));
            v_e  := signed(resize(s_h1, 13)) + shift_right(v_e, 3);
            s_h1 <= unsigned(v_e(11 downto 0));
            v_e  := signed(resize(s_h1, 13)) - signed(resize(s_h2, 13));
            v_e  := signed(resize(s_h2, 13)) + shift_right(v_e, 3);
            s_h2 <= unsigned(v_e(11 downto 0));
            -- luma 0 .. 255 (Osc at twice the level)
            if c_osc = '1' then
                if s_h2(11) = '1' then s_lum <= (others => '1'); else s_lum <= s_h2(10 downto 3); end if;
            else
                s_lum <= s_h2(11 downto 4);
            end if;
            -- the camera's depth: dl = luma - the field's mean (AC coupled); depth = min(255, 3 |dl|), side = dl > 0
            -- (K6 scales the cell's 4-bit depth in the pixel path)
            s_dl <= signed(resize(s_lum, 10)) - signed(resize(c_mk, 10));
            if s_dl < 0 then s_ca <= unsigned(-s_dl); else s_ca <= unsigned(s_dl); end if;
            if s_dl > 0 then s_cb1 <= '1'; else s_cb1 <= '0'; end if;
            v_cp := resize(s_ca, 11) + shift_left(resize(s_ca, 11), 1);
            if v_cp > 255 then s_cp <= (others => '1'); else s_cp <= v_cp(7 downto 0); end if;
            s_cb <= s_cb1;
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- Line engine: kicked at each line's end (and once in the zone for line 0), computes the next line: the row
    -- accumulator, parity, generation, epoch phase, skew offset, seed window, the DDA start (o_frac x CW) and the row
    -- hash (g x 0x6D2B), then two priming reads for the neighbourhood window.
    ---------------------------------------------------------------------------
    p_line : process(clk)
        variable v_y  : unsigned(13 downto 0);
        variable v_o  : signed(18 downto 0);
        variable v_r  : unsigned(13 downto 0);
        variable v_tm : unsigned(8 downto 0);
        variable v_uh : unsigned(16 downto 0);
    begin
        if rising_edge(clk) then
            e_zk <= '0';
            if s_zone = '1' and s_zc = 2000 then e_zk <= '1'; end if;
            e_ev <= "00";
            if e_zk = '1' then
                e_st <= to_unsigned(5, 6); e_l0 <= '1';
                e_yacc <= resize(f_ph, 14); e_rc <= (others => '0'); e_par <= '0'; e_new <= '0';
                e_t <= f_t0; e_g <= f_g0; e_o <= f_o0; e_ec <= f_ec; e_u <= f_u0;
            elsif s_gav_sr(0) = '1' and g_avid = '0' then
                e_st <= to_unsigned(1, 6); e_l0 <= '0';
            elsif e_st /= 0 then
                e_st <= e_st + 1;
                case to_integer(e_st) is
                    when 1 => e_yacc <= e_yacc + resize(s_ys, 14);
                    when 2 =>
                        if e_yacc >= resize(c_cv8, 14) then
                            e_yacc <= e_yacc - resize(c_cv8, 14); e_new <= '1';
                        else
                            e_new <= '0';
                        end if;
                    when 3 =>
                        if e_new = '1' then
                            e_par <= not e_par;
                            if e_rc /= 3 then e_rc <= e_rc + 1; end if;
                            e_t <= e_t + 1;
                            e_g <= e_g + 1;
                            e_o <= e_o - resize(c_sg, 19);
                        end if;
                    when 4 =>
                        if e_new = '1' then
                            if e_t >= c_ep then e_t <= (others => '0'); e_ec <= e_ec + 1; end if;
                            if e_o < 0 then e_o <= e_o + signed(resize(c_n8, 19));
                            elsif e_o >= signed(resize(c_n8, 19)) then e_o <= e_o - signed(resize(c_n8, 19)); end if;
                        end if;
                    when 5 =>
                        if e_new = '1' then
                            if e_t = 0 then e_u <= (others => '0'); else e_u <= e_u + resize(c_ku, 17); end if;
                        end if;
                    when 6 =>
                        e_c0 <= unsigned(e_o(17 downto 8));
                        e_ma <= resize(c_cw, 22); e_mb <= resize(unsigned(e_o(7 downto 0)), 16); e_macc <= (others => '0');
                    when 15 =>                    -- r0 = CW - o_frac x CW; then the row hash g x 0x6D2B
                        v_r := c_cw - resize(e_macc(21 downto 8), 14);
                        e_r0 <= v_r;
                        e_ma <= resize(e_g, 22); e_mb <= x"6D2B"; e_macc <= (others => '0');
                    when 16 =>
                        if e_r0 <= 256 then
                            if e_c0 = c_nm1 then e_c0 <= (others => '0'); else e_c0 <= e_c0 + 1; end if;
                            e_r0 <= e_r0 + resize(c_cw, 14);
                        end if;
                    when 32 =>
                        n_hg <= e_macc(15 downto 0) xor shift_right(e_macc(15 downto 0), 7);
                    when 33 =>                    -- the pipeline has drained: the line registers take the next line
                        l_t0 <= resize(e_t, 10); l_t1 <= resize(e_t, 10) + 1; l_t2 <= resize(e_t, 10) + 2;
                        if e_t = 0 then l_tz <= '1'; else l_tz <= '0'; end if;
                        if c_tk = 8 then
                            l_ulo <= e_u(15 downto 8);
                            v_uh := e_u + resize(c_ku, 17);
                            l_uhi <= v_uh(16 downto 8);
                            l_fc <= e_ec;
                        else
                            case to_integer(c_tk) is
                                when 1 =>
                                    v_tm := shift_left(resize(e_t(0 downto 0), 9), 7); l_fc <= e_t(2 downto 1);
                                    l_ulo <= v_tm(7 downto 0); l_uhi <= v_tm + 128;
                                when 3 =>
                                    v_tm := shift_left(resize(e_t(2 downto 0), 9), 5); l_fc <= e_t(4 downto 3);
                                    l_ulo <= v_tm(7 downto 0); l_uhi <= v_tm + 32;
                                when 5 =>
                                    v_tm := shift_left(resize(e_t(4 downto 0), 9), 3); l_fc <= e_t(6 downto 5);
                                    l_ulo <= v_tm(7 downto 0); l_uhi <= v_tm + 8;
                                when others =>
                                    v_tm := shift_left(resize(e_t(5 downto 0), 9), 2); l_fc <= e_t(7 downto 6);
                                    l_ulo <= v_tm(7 downto 0); l_uhi <= v_tm + 4;
                            end case;
                        end if;
                        l_par <= e_par; l_g <= e_g; l_ec <= e_ec;
                        if e_l0 = '1' then
                            l_gen <= '0'; l_copy <= '1'; l_cap <= '0'; l_hl <= '0';
                        else
                            l_gen <= e_new; l_copy <= '0';
                            if e_new = '1' and e_rc = 1 then l_cap <= c_kcap; else l_cap <= '0'; end if;
                            if e_rc /= 0 and (e_yacc < resize(c_hlim, 14) or c_full = '1') then l_hl <= '1'; else l_hl <= '0'; end if;
                        end if;
                        l_wr <= '0'; if e_l0 = '1' or e_new = '1' then l_wr <= '1'; end if;
                        l_hg <= n_hg;
                        l_c0 <= e_c0; l_r0 <= e_r0;
                        if e_c0 = 0 then e_pa <= c_nm1; else e_pa <= e_c0 - 1; end if;
                        e_pb <= e_c0;
                        rd_par <= e_par; rd_copy <= e_l0;
                    when 34 => e_ev <= "01";                                   -- priming read A: prev (c0 - 1)
                    when 35 => e_ev <= "10";                                   -- priming read B: prev c0
                    when 36 => e_st <= (others => '0');
                    when others => null;
                end case;
                -- one serial multiplier: o_frac x CW (8 iterations, st 7 .. 14), g x 0x6D2B mod 2^16 (st 16 .. 31)
                if (e_st >= 7 and e_st <= 14) or (e_st >= 16 and e_st <= 31) then
                    if e_mb(0) = '1' then e_macc <= e_macc + e_ma; end if;
                    e_ma <= e_ma(20 downto 0) & '0'; e_mb <= '0' & e_mb(15 downto 1);
                end if;
            end if;
            if e_st = 5 and e_l0 = '1' then
                -- line 0: the stored row; its t, u come straight from the field values
                null;
            end if;

        end if;
    end process p_line;

    ---------------------------------------------------------------------------
    -- Cell DDA (stage 1): main cell k (and N - 1 - k), k + 1 (and N - 2 - k), the remaining distance to the end of the
    -- cell; a boundary inside a pixel advances the cell and gives the old cell's share (lam, Q8 px).  The two priming
    -- reads run as pseudo-events in the blank.  Read addresses: prev bank k + 1, cur bank k, seed store k + 1 + d.
    ---------------------------------------------------------------------------
    p_dda : process(clk)
        variable v_ri : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            d1_pev <= '0';
            if e_ev = "01" then
                d1_kp <= e_pa; d1_pev <= '1'; d1_ev <= '0';
            elsif e_ev = "10" then
                d1_kp <= e_pb; d1_k <= e_pa; d1_pev <= '1'; d1_ev <= '0';
            elsif g_start = '1' then
                d1_k <= l_c0;
                if l_c0 = c_nm1 then d1_kp <= (others => '0'); else d1_kp <= l_c0 + 1; end if;
                d1_bnd <= '0'; d1_lam <= (others => '0'); d1_ev <= '1'; d1_first <= '1';
                d1_ri <= l_r0 - 256;
            elsif g_avid = '1' then
                if d1_ri <= 256 then
                    d1_first <= '0';
                    d1_bnd <= '1'; d1_lam <= d1_ri(8 downto 0); d1_ev <= '1';
                    v_ri := d1_ri + c_cw;
                    d1_ri <= v_ri - 256;
                    if d1_k = c_nm1 then d1_k <= (others => '0'); else d1_k <= d1_k + 1; end if;
                    if d1_k = c_nm2 then d1_kp <= (others => '0'); else d1_kp <= d1_kp + 1; end if;   -- kp = k + 1 mod N
                else
                    d1_bnd <= '0'; d1_lam <= (others => '0'); d1_ev <= '0';
                    d1_ri <= d1_ri - 256;
                end if;
            else
                d1_ev <= '0';
            end if;
        end if;
    end process p_dda;
    -- bank / store read addresses (registered DDA outputs, muxed by the row parity)
    b0_ra <= d1_kp when rd_par = '1' else r12_k;          -- row parity 1: bank 0 holds the row above
    b1_ra <= d1_kp when rd_par = '0' else r12_k;
    st_ra <= d1_kp;

    ---------------------------------------------------------------------------
    -- Pixel pipeline (stage 1 = the DDA registers)
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_ab : signed(10 downto 0);
        variable v_x  : unsigned(15 downto 0);
        variable v_s  : unsigned(3 downto 0);
        variable v_a  : unsigned(1 downto 0);
        variable v_ag : unsigned(3 downto 0);
        variable v_sd, v_sl : unsigned(1 downto 0);
        variable v_w, v_wc, v_wl : std_logic_vector(7 downto 0);
        variable v_cs : unsigned(1 downto 0);
        variable v_g  : unsigned(13 downto 0);
        variable v_t  : unsigned(17 downto 0);
        variable v_e  : signed(15 downto 0);
        variable v_cc : unsigned(9 downto 0);
        variable v_kc : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            -- 2: folded index, flags; the camera choice at this pixel; the seed-store address range; wall columns
            -- kc = N - 1 - k; the right half (kc < k) is k > (N - 1) / 2
            v_kc := c_nm1 - d1_k;
            if c_mir = '1' and d1_k > c_hf then q2_fk <= v_kc; q2_rt <= '1'; else q2_fk <= d1_k; q2_rt <= '0'; end if;
            if d1_k = 0 then q2_k0 <= '1'; else q2_k0 <= '0'; end if;
            if d1_k = c_nm1 then q2_kl <= '1'; else q2_kl <= '0'; end if;
            if c_wall = '1' and (d1_k = c_w1 or d1_k = c_w2) then q2_wcol <= '1'; else q2_wcol <= '0'; end if;
            -- the chamber of the folded cell (Wall): left of w1 / right of w2 (never under Mirror) / middle
            if c_wall = '1' and (d1_k < c_w1 or (c_mir = '1' and d1_k > c_w2)) then q2_lo <= '1'; else q2_lo <= '0'; end if;
            if c_wall = '1' and c_mir = '0' and d1_k > c_w2 then q2_hi <= '1'; else q2_hi <= '0'; end if;
            q2_ev <= d1_ev; q2_pev <= d1_pev; q2_first <= d1_first; q2_l4 <= d1_lam(8 downto 5);
            if signed(resize(d1_ri, 15)) > c_cfl then q2_cfl <= '1'; else q2_cfl <= '0'; end if;   -- pos + 128 < LW
            q2_cp <= s_cp(7 downto 4); q2_cb <= s_cb;
            if c_clear = '1' or d1_kp >= c_ncap then q2_stz <= '1'; else q2_stz <= '0'; end if;

            -- 3: the row above into fabric (bank or, on the copy line, the seed store); hash, front distance
            if rd_copy = '1' then
                if q2_stz = '1' then q3_pw <= "001111"; else q3_pw <= st_q(5 downto 0); end if;
            elsif rd_par = '1' then
                q3_pw <= b0_q(7 downto 6) & b0_q(4 downto 1);
            else
                q3_pw <= b1_q(7 downto 6) & b1_q(4 downto 1);
            end if;
            q3_a1 <= resize(q2_fk, 16) + shift_left(resize(q2_fk, 16), 3) + shift_left(resize(q2_fk, 16), 5);
            if q2_lo = '1' then v_cc := c_c1; elsif q2_hi = '1' then v_cc := c_c3; else v_cc := c_c2; end if;
            q3_ds <= signed(resize(q2_fk, 11)) - signed(resize(v_cc, 11));
            q3_fk <= q2_fk; q3_rt <= q2_rt; q3_k0 <= q2_k0; q3_kl <= q2_kl; q3_wcol <= q2_wcol;
            q3_ev <= q2_ev; q3_pev <= q2_pev; q3_first <= q2_first; q3_cfl <= q2_cfl; q3_cp <= q2_cp; q3_cb <= q2_cb; q3_l4 <= q2_l4;
            -- the neighbourhood window shifts on every event
            if q3_ev = '1' or q3_pev = '1' then
                w_c <= w_r; w_r <= q3_pw;
            end if;

            -- 4: the window of this pixel's cell (on an event it shifts this clock: l = w_c, c = w_r, r = the new
            -- word; dead walls substitute at the ring ends); hash, |front distance|
            if q3_ev = '1' then
                if c_wall = '1' and q3_k0 = '1' then p_l(4) <= "00"; else p_l(4) <= unsigned(w_c(5 downto 4)); end if;
                p_c(4) <= w_r;
                if c_wall = '1' and q3_kl = '1' then p_r(4) <= "00"; else p_r(4) <= unsigned(q3_pw(5 downto 4)); end if;
                p_cp(4) <= q3_cp; p_cb(4) <= q3_cb;
            end if;
            p_fk(4) <= q3_fk; p_rt(4) <= q3_rt; p_wcol(4) <= q3_wcol; p_ev(4) <= q3_ev;
            p_first(4) <= q3_first; p_cfl(4) <= q3_cfl;
            p4_a2 <= q3_a1 + l_hg;
            v_ab := abs(q3_ds);
            p4_dab <= unsigned(v_ab(9 downto 0));
            for i in 5 to 8 loop p_l(i) <= p_l(i - 1); p_r(i) <= p_r(i - 1); end loop;
            for i in 5 to 7 loop p_c(i) <= p_c(i - 1); end loop;
            p_c(12) <= cr_q(8 downto 3); p_c(13) <= p_c(12);
            for i in 9 to 13 loop p_dec(i) <= p_dec(i - 1); p_pol(i) <= p_pol(i - 1); end loop;
            for i in 5 to 6 loop p_cp(i) <= p_cp(i - 1); end loop;
            for i in 5 to 7 loop p_cb(i) <= p_cb(i - 1); end loop;
            p7_cd <= p_cp(6) * c_k64;                                    -- the cell's depth x K6 (16ths)
            for i in 5 to 7 loop p_fk(i) <= p_fk(i - 1); p_rt(i) <= p_rt(i - 1); p_wcol(i) <= p_wcol(i - 1); end loop;
            p_ev(12) <= cr_q(2); p_first(12) <= cr_q(1); p_cfl(12) <= cr_q(0);
            for i in 13 to 15 loop p_ev(i) <= p_ev(i - 1); p_first(i) <= p_first(i - 1); p_cfl(i) <= p_cfl(i - 1); end loop;
            -- 5, 6, 7: hash rounds; the wrapped front distance
            v_x := p4_a2 xor shift_right(p4_a2, 5);
            p5_a3 <= v_x + shift_left(v_x, 4);
            p5_dab <= resize(p4_dab, 11);
            p5_dw <= resize(c_n, 11) - resize(p4_dab, 11);
            v_x := p5_a3 xor shift_right(p5_a3, 9);
            p6_a4 <= v_x + shift_left(v_x, 7);
            if c_wall = '0' and c_mir = '0' and p5_dw < p5_dab then p6_dd <= p5_dw; else p6_dd <= p5_dab; end if;
            v_x := p6_a4 xor shift_right(p6_a4, 4);
            p7_h1 <= v_x(7 downto 0); p7_h2 <= v_x(15 downto 8);
            if p6_dd = resize(l_t1, 11) or p6_dd = resize(l_t2, 11) or p_wcol(6) = '1' then p7_fr <= '1'; else p7_fr <= '0'; end if;
            if p6_dd = resize(l_t0, 11) then p7_fe <= '1'; else p7_fe <= '0'; end if;
            p7_fg <= resize(p_fk(6), 16) + l_g;
            -- 8: the rule (alloyed by the hash), the neighbourhood (mirrored in the right half), the turbulence
            if p7_h1 < c_tf then v_s := resize(c_ti, 4) + 1; else v_s := resize(c_ti, 4); end if;
            if c_alloy = '1' and p7_fg(5) = '1' then v_s := v_s + 1; end if;
            if v_s > 7 then p8_sel <= to_unsigned(7, 3); else p8_sel <= v_s(2 downto 0); end if;
            if p_rt(7) = '1' then
                p8_nb <= p_r(7) & unsigned(p_c(7)(5 downto 4)) & p_l(7);
            else
                p8_nb <= p_l(7) & unsigned(p_c(7)(5 downto 4)) & p_r(7);
            end if;
            if c_q /= 0 and p7_fe = '1' and p7_h2 < c_q then p8_rn <= '1'; else p8_rn <= '0'; end if;
            if c_lcol = '1' then p8_rv <= f_seedst(l_ec + 2); else p8_rv <= f_seedst(p7_h1(1 downto 0)); end if;
            p8_fr <= p7_fr; p8_fe <= p7_fe;
            if p7_h2(7 downto 4) < p7_cd(7 downto 4) then p_dec(8) <= '1'; else p_dec(8) <= '0'; end if;
            p_pol(8) <= p_cb(7) xor c_pal;
            rk_ra <= p_fk(7);
            -- 9: rule ROM address; (rank RAM reads)
            ru_a <= c_m & p8_sel & p8_nb;
            p9_rn <= p8_rn; p9_rv <= p8_rv; p9_fr <= p8_fr; p9_fe <= p8_fe;
            -- 10: rank into fabric
            p10_rk <= unsigned(rk_q);
            p10_rn <= p9_rn; p10_rv <= p9_rv; p10_fr <= p9_fr; p10_fe <= p9_fe;
            -- 11: rule into fabric; the seed's phase (the rank bit-reversed: a van der Corput spread)
            p11_ru <= unsigned(ru_q);
            p11_rk <= p10_rk;
            for i in 0 to 7 loop p11_ph(i) <= p10_rk(7 - i); end loop;          -- the seed's phase: bit-reversed rank
            p11_rn <= p10_rn; p11_rv <= p10_rv; p11_fr <= p10_fr; p11_fe <= p10_fe;
            -- 12: front clears; does a seed fire here?  The cell index replayed (first event loads the line's c0)
            if p11_fr = '1' then p12_ar <= "00"; else p12_ar <= p11_ru; end if;
            if (p11_rk < c_nseed and p11_ph >= l_ulo and resize(p11_ph, 9) < l_uhi) or
               (l_tz = '1' and (p11_fe = '1' or (c_boot = '1' and p11_rk(7 downto 5) = "000"))) then
                p12_fi <= '1';
            else
                p12_fi <= '0';
            end if;
            case to_integer(c_sk) is
                when 0      => p12_sv <= f_seedst(p11_rk(1 downto 0) + l_fc);
                when 1      => p12_sv <= "01" + ("0" & l_fc(0));
                when 2      => p12_sv <= l_fc;
                when others => p12_sv <= "01";
            end case;
            p12_rn <= p11_rn; p12_rv <= p11_rv;
            if cr_q(2) = '1' then
                if cr_q(1) = '1' then
                    r12_k <= l_c0;
                elsif r12_k = c_nm1 then
                    r12_k <= (others => '0');
                else
                    r12_k <= r12_k + 1;
                end if;
            end if;
            -- 13: the new state (copy line: the stored row)
            if l_copy = '1' then
                p13_a <= unsigned(p_c(12)(5 downto 4));
            elsif p12_rn = '1' then
                p13_a <= p12_rv;
            elsif p12_fi = '1' then
                p13_a <= p12_sv;
            else
                p13_a <= p12_ar;
            end if;
            r13_k <= r12_k;
            -- 14: age; the new word {A, dec, age}; the cur-row word read at stage 12 into fabric
            if l_copy = '1' then
                v_ag := unsigned(p_c(13)(3 downto 0));
                v_w := std_logic_vector(p13_a) & '0' & std_logic_vector(v_ag) & '0';
            else
                if p13_a = unsigned(p_c(13)(5 downto 4)) then
                    if unsigned(p_c(13)(3 downto 0)) = 15 then v_ag := to_unsigned(15, 4); else v_ag := unsigned(p_c(13)(3 downto 0)) + 1; end if;
                else
                    v_ag := (others => '0');
                end if;
                v_w := std_logic_vector(p13_a) & p_dec(13) & std_logic_vector(v_ag) & p_pol(13);
            end if;
            p14_w <= v_w;
            if p_ev(13) = '1' then p14_wl <= p14_w; end if;
            p14_ca <= unsigned(p_c(13)(5 downto 4));
            r14_k <= r13_k;
            if rd_par = '1' then c14_q <= b1_q; else c14_q <= b0_q; end if;
            -- 15: write back (gen / copy lines, once per cell); the seed-store capture (row 1); the shown words
            b0_we <= '0'; b1_we <= '0'; st_we <= '0';
            if l_wr = '1' and p_ev(14) = '1' and s_gav_sr(12) = '1' then
                if l_par = '0' then b0_we <= '1'; else b1_we <= '1'; end if;
                if l_cap = '1' then st_we <= '1'; end if;
            end if;
            bw_a <= r14_k; bw_d <= p14_w;
            st_wa <= r14_k; st_wd <= "00" & p14_w(7 downto 6) & p14_w(4 downto 1);
            if p_ev(14) = '1' then
                v_wc := c14_q; v_wl := h_wc;
                h_wc <= c14_q; h_wl <= h_wc;
            else
                v_wc := h_wc; v_wl := h_wl;
            end if;
            if l_wr = '1' then
                p15_w <= p14_w;
                if p_ev(14) = '1' then p15_wl <= p14_wl; end if;
            else
                p15_w <= v_wc; p15_wl <= v_wl;
            end if;
            p15_ca <= p14_ca;

            -- 16: complement view, colour states, contour edges; the age product (two halves)
            -- the camera's view: a picked cell moves to its tone's end (pol: dead -> state 3, live stays; else -> dead)
            v_a := unsigned(p15_w(7 downto 6));
            if p15_w(5) = '1' then
                if p15_w(0) = '1' then
                    if v_a = 0 then v_sd := "11"; else v_sd := v_a; end if;
                else
                    v_sd := "00";
                end if;
            else
                v_sd := v_a;
            end if;
            v_a := unsigned(p15_wl(7 downto 6));
            if p15_wl(5) = '1' then
                if p15_wl(0) = '1' then
                    if v_a = 0 then v_sl := "11"; else v_sl := v_a; end if;
                else
                    v_sl := "00";
                end if;
            else
                v_sl := v_a;
            end if;
            v_cs := f_dmap(c_rev, v_sd);
            p16_cs <= v_cs; p16_csl <= f_dmap(c_rev, v_sl);
            p16_csa <= f_dmap(c_rev, p15_ca);
            -- contour: lineage families draw live / dead boundaries, the others boundaries of unlike colour states
            p16_ev <= '0';
            if p_cfl(15) = '1' and p_first(15) = '0' then
                if c_lcol = '1' then
                    if (v_sd = 0) /= (v_sl = 0) then p16_ev <= '1'; end if;
                else
                    if v_cs /= f_dmap(c_rev, v_sl) then p16_ev <= '1'; end if;
                end if;
            end if;
            p16_eh <= '0';
            if l_hl = '1' then
                if c_lcol = '1' then
                    if (v_sd = 0) /= (p15_ca = 0) then p16_eh <= '1'; end if;
                else
                    if v_cs /= f_dmap(c_rev, p15_ca) then p16_eh <= '1'; end if;
                end if;
            end if;
            p16_dec <= p15_w(5); p16_dz <= p15_w(0) and c_pal;
            -- age index = (age x g) >> 10: live g = K5 (toward white-hot), dead g = 64 x 16384 / K5 (the tail)
            if v_cs = 0 then v_g := c_gd; p16_dead <= '1'; else v_g := resize(c_k5e, 14); p16_dead <= '0'; end if;
            v_ag := unsigned(p15_w(4 downto 1));
            v_t := (others => '0');
            if v_ag(0) = '1' then v_t := v_t + resize(v_g, 18); end if;
            if v_ag(1) = '1' then v_t := v_t + shift_left(resize(v_g, 18), 1); end if;
            p16_pa <= v_t;
            v_t := (others => '0');
            if v_ag(2) = '1' then v_t := v_t + shift_left(resize(v_g, 18), 2); end if;
            if v_ag(3) = '1' then v_t := v_t + shift_left(resize(v_g, 18), 3); end if;
            p16_pb <= v_t;
            -- 17: the age index
            p17_cs <= p16_cs; p17_ev <= p16_ev; p17_eh <= p16_eh;
            if p16_ev = '1' then p17_nb <= p16_csl; else p17_nb <= p16_csa; end if;
            v_t := p16_pa + p16_pb;
            if p16_dec = '1' then
                if p16_dz = '1' then p17_ai <= (others => '0'); else p17_ai <= (others => '1'); end if;
            elsif p16_dead = '1' and (c_flat = '1' or v_t(17 downto 10) > 15) then p17_ai <= to_unsigned(15, 4);
            else p17_ai <= v_t(13 downto 10); end if;
            -- 18: palette address
            if c_cont = '1' then
                if p17_ev = '1' or p17_eh = '1' then
                    if p17_nb > p17_cs then v_cs := p17_nb; else v_cs := p17_cs; end if;
                    pa_a <= '0' & c_pal & v_cs & "0000";
                else
                    -- interiors: the ground for dead cells, a dim afterglow step per colour state for live ones
                    case to_integer(p17_cs) is
                        when 0      => pa_a <= '0' & c_pal & "00" & "1111";
                        when 1      => pa_a <= '0' & c_pal & "00" & "0001";
                        when 2      => pa_a <= '0' & c_pal & "00" & "0100";
                        when others => pa_a <= '0' & c_pal & "00" & "0111";
                    end case;
                end if;
            else
                pa_a <= '0' & c_pal & p17_cs & p17_ai;
            end if;
            -- 19: palette (EBR); 20: fabric
            p20_y <= unsigned(pa_q(31 downto 22)); p20_u <= unsigned(pa_q(21 downto 12)); p20_v <= unsigned(pa_q(11 downto 2));
            -- 21: the old cell's luma = the previous pixel's; the difference (chroma is box-filtered: no blend)
            p21_y <= p20_y; p21_u <= p20_u; p21_v <= p20_v;
            p21_dy <= signed(resize(p21_y, 11)) - signed(resize(p20_y, 11));
            -- 22: (old - new) x lam4, two partial sums (contour: no blend)
            v_e := (others => '0');
            if c_cont = '0' then
                if l_q(0) = '1' then v_e := v_e + shift_left(resize(p21_dy, 16), 1); end if;
                if l_q(1) = '1' then v_e := v_e + shift_left(resize(p21_dy, 16), 2); end if;
            end if;
            p22_a <= v_e;
            v_e := (others => '0');
            if c_cont = '0' then
                if l_q(2) = '1' then v_e := v_e + shift_left(resize(p21_dy, 16), 3); end if;
                if l_q(3) = '1' then v_e := v_e + shift_left(resize(p21_dy, 16), 4); end if;
            end if;
            p22_b <= v_e;
            p22_y <= p21_y; p22_u <= p21_u; p22_v <= p21_v;
            -- 23: sum
            p23_p <= p22_a + p22_b;
            p23_y <= p22_y; p23_u <= p22_u; p23_v <= p22_v;
            -- 24: new + product / 16; black off the generated avid (s_gav_sr(21) = the stage-23 pixel's avid)
            if s_gav_sr(21) = '0' then
                s_y24 <= to_unsigned(64, 10); s_u24 <= to_unsigned(512, 10); s_v24 <= to_unsigned(512, 10);
            else
                v_e := signed(resize(p23_y, 16)) + shift_right(p23_p, 4); s_y24 <= unsigned(v_e(9 downto 0));
                s_u24 <= p23_u; s_v24 <= p23_v;
            end if;
            s_bah <= s_bah(6 downto 0) & s_gav_sr(21);
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- Output conditioning: chroma through one [1 2 2 2 2 2 2 2 1]/16 box (the running 8-sum and its copy one pixel
    -- back, snapping to neutral once 8 blank samples are in), luma [1 2 1]/4 centred with it, luma 13/16, gate
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_sc : unsigned(13 downto 0);
        variable v_dl : unsigned(9 downto 0);
        variable v_l  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- 25: running sums
            if s_bah = "00000000" then
                s_bau <= to_unsigned(4096, 13); s_bav <= to_unsigned(4096, 13);
            else
                s_bau <= s_bau + s_u24 - unsigned(s_fa(19 downto 10));
                s_bav <= s_bav + s_v24 - unsigned(s_fa(9 downto 0));
            end if;
            s_baud <= s_bau; s_bavd <= s_bav;
            s_yd(0) <= s_y24;
            for i in 1 to 5 loop s_yd(i) <= s_yd(i - 1); end loop;
            -- 26: box output (centre = the stage-24 pixel 4 back); luma [1 2 1] about the same pixel
            v_sc := resize(s_bau, 14) + s_baud; s_u26 <= v_sc(13 downto 4);
            v_sc := resize(s_bav, 14) + s_bavd; s_v26 <= v_sc(13 downto 4);
            v_l := resize(s_yd(3), 12) + shift_left(resize(s_yd(4), 12), 1) + resize(s_yd(5), 12);
            s_y26 <= v_l(11 downto 2);
            -- 27: luma 13/16
            if s_y26 > 64 then v_dl := s_y26 - 64; else v_dl := (others => '0'); end if;
            s_y27 <= s_y26 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
            s_u27 <= s_u26; s_v27 <= s_v26;
            s_y28 <= s_y27; s_u28 <= s_u27; s_v28 <= s_v27;
            -- 29: blanking gate (the content of stage 29 is the pixel whose avid is s_gav_sr(C_LAT - 1) next clock)
            if s_gav_sr(C_LAT - 2) = '1' then
                s_y29 <= s_y28; s_u29 <= s_u28; s_v29 <= s_v28;
            else
                s_y29 <= to_unsigned(64, 10); s_u29 <= to_unsigned(512, 10); s_v29 <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s_y29);
    data_out.u       <= std_logic_vector(s_u29);
    data_out.v       <= std_logic_vector(s_v29);
    data_out.hsync_n <= y_q(0);
    data_out.vsync_n <= y_q(1);
    data_out.field_n <= y_q(2);
    data_out.avid    <= s_gav_sr(C_LAT - 1);

end architecture automaton;
