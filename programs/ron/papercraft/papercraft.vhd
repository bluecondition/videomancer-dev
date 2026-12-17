-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Papercraft
-- Author:              czartroniks
--
-- The picture folded out of paper: flat triangular faces whose corners are
-- pulled onto the picture's own edges, each face one colour and lit as a fold.
--
-- Engine:
--   store    last field's picture as 80 x 45 cells (80 x 48 at SD): 6-bit luma
--            a cell, 6-bit U and V per 2 x 2 cells. A stored value changes
--            only when the new mean leaves its step by half a step, so a
--            still picture gives a still mesh
--   mesh     a staggered lattice of corners (pitch = Faces). A sequencer makes
--            it a row at a time, just ahead of the scan: each corner looks at
--            a 4 x 4 block of cells, takes the grid corner with the strongest
--            diagonal difference (Roberts cross), and moves toward it by
--            Snap x strength, never further than 0.28 of the pitch, so no
--            triangle can turn over. The move is eased field to field (a
--            memory of every corner's offset) and a slow wobble is added
--            (Speed)
--   strips   two rows of corners make a strip of triangles in zigzag order.
--            Per strip: every zigzag edge's slope (a serial divider) and
--            start, every face's colour (the cell under its middle, lit by
--            the brightness across it, then the palette), and the lower
--            row's outline as segments. Four strips are kept. Camera
--            strength is applied here: to each face's colour, and to Snap
--            and Fold
--   lines    once a line, for the two strips the line can be in, every edge's
--            x is stepped (edges not yet reached, or passed, stand still) and
--            the ones that increase are written as a list: x, the face to
--            the left, the width of the join (wider on a slanting edge)
--   pixels   two list walkers (one a strip) and one outline stepper (the row
--            of corners between the two strips). The outline says which
--            strip the pixel is in; the walker gives the face. A join is the
--            run of pixels right of an edge, and the lines across the
--            outline: a crease, a gap to the ground with one half a face's
--            side in shade, or the wire alone
--   output   [1 2 1] on Y, U and V, blanked outside a generated avid
--            (parity-locked start)
--
-- Latency: 24 clocks in every mode (the picture comes from the store, so only
-- the syncs are delayed). processing_delay_clks = 24.
--
-- Register map:
--   registers_in(0)    K1 Snap     how strongly the corners are pulled onto edges
--   registers_in(1)    K2 Fold     the light on the folds
--   registers_in(2)    K3 Apart    the faces shrink and the ground shows
--   registers_in(3)    K4 Speed    the corners drift
--   registers_in(4)    K5 Palette  natural / vivid / white card / kraft / pastel / neon / mono / blueprint
--   registers_in(5)    K6 Video    camera strength
--   registers_in(6)(0) S7  Crease  Off / On
--   registers_in(6)(1) S8  Ground  Black / White
--   registers_in(6)(2) S9  Lamp    Left / Right
--   registers_in(6)(3) S10 Draw    Faces / Wire
--   registers_in(6)(4) S11 Source  Video / Osc
--   registers_in(7)    P12 Faces   the size of the faces, 64 .. 160 pixels at 1080p
--   registers_in(8)    timing ID (3 downto 0)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture papercraft of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 24;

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

    -- a cell's place in the luma store: row x 80 + column, both held inside the store
    function f_cell(r, c : signed(7 downto 0); rmax : unsigned(5 downto 0)) return unsigned is
        variable rr : unsigned(5 downto 0);
        variable cc : unsigned(6 downto 0);
    begin
        if r < 0 then
            rr := (others => '0');
        elsif r > signed(resize(rmax, 8)) then
            rr := rmax;
        else
            rr := unsigned(r(5 downto 0));
        end if;
        if c < 0 then
            cc := (others => '0');
        elsif c > 79 then
            cc := to_unsigned(79, 7);
        else
            cc := unsigned(c(6 downto 0));
        end if;
        return resize(rr & "000000", 12) + resize(rr & "0000", 12) + resize(cc, 12);
    end function;

    -- a corner's offset eased toward its target: a quarter of the way, at least one step, still inside +-1
    function f_ease(t, o : signed(5 downto 0)) return signed is
        variable d, s : signed(6 downto 0);
    begin
        d := resize(t, 7) - resize(o, 7);
        if d >= 2 then
            s := shift_right(d, 2);
            if s = 0 then
                s := to_signed(1, 7);
            end if;
        elsif d <= -2 then
            s := shift_right(d, 2);
        else
            s := (others => '0');
        end if;
        s := resize(o, 7) + s;
        return s(5 downto 0);
    end function;

    -- a triangle wave, -32 .. 31
    function f_tri(p : unsigned(7 downto 0)) return signed is
        variable t : unsigned(6 downto 0);
        variable r : signed(7 downto 0);
    begin
        if p(7) = '1' then
            t := not p(6 downto 0);
        else
            t := p(6 downto 0);
        end if;
        r := signed(resize(t, 8)) - 64;
        return resize(shift_right(r, 1), 7);
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_sy  is array (0 to 4095) of std_logic_vector(5 downto 0);
    type t_sc  is array (0 to 1023) of std_logic_vector(11 downto 0);
    type t_r16 is array (0 to 255) of std_logic_vector(15 downto 0);
    type t_r32 is array (0 to 255) of std_logic_vector(31 downto 0);

    signal r_sy : t_sy  := (others => (others => '0'));   -- store: cell luma
    signal r_sc : t_sc  := (others => (others => '0'));   -- store: U & V (signed) per 2 x 2 cells
    signal r_cy : t_r16 := (others => (others => '0'));   -- column sums: luma
    signal r_cc : t_r16 := (others => (others => '0'));   -- column sums: U & V per two columns
    signal r_cm : t_sc  := (others => (others => '0'));   -- every corner's eased offset: row (5) & corner (5)
    signal r_ct : t_r16 := (others => (others => '0'));   -- two rows of corners: half & corner (5) & word
    signal r_xm : t_r32 := (others => (others => '0'));   -- edges: slot (2) & edge (6): x + 256 (12.8) & slope (4.8)
    signal r_ey : t_r16 := (others => (others => '0'));   -- edges: first and last line, counted from the strip's start
    signal r_li : t_r32 := (others => (others => '0'));   -- line lists: bank & strip parity & entry (6)
    signal r_fc : t_r16 := (others => (others => '0'));   -- faces: slot (2) & face (6): Y6 U5 V5
    signal r_ol : t_r32 := (others => (others => '0'));   -- outlines: slot (2) & segment (5): end x, start y, slope

    signal s_yq   : std_logic_vector(5 downto 0) := (others => '0');
    signal s_cq, s_cmq : std_logic_vector(11 downto 0) := (others => '0');
    signal s_cyq, s_ccq, s_ctq, s_eyq, s_fcq : std_logic_vector(15 downto 0) := (others => '0');
    signal s_xmq, s_liq, s_olq : std_logic_vector(31 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_sy : signal is true;
    attribute no_rw_check of r_sc : signal is true;
    attribute no_rw_check of r_cy : signal is true;
    attribute no_rw_check of r_cc : signal is true;
    attribute no_rw_check of r_cm : signal is true;
    attribute no_rw_check of r_ct : signal is true;
    attribute no_rw_check of r_xm : signal is true;
    attribute no_rw_check of r_ey : signal is true;
    attribute no_rw_check of r_li : signal is true;
    attribute no_rw_check of r_fc : signal is true;
    attribute no_rw_check of r_ol : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid     : std_logic_vector(3 downto 0) := (others => '0');
    signal s_vstep_x : unsigned(2 downto 0) := "010";
    signal s_vstep_y : unsigned(11 downto 0) := (others => '0');
    signal s_wm1     : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_fstep   : unsigned(3 downto 0) := (others => '0');
    signal s_cwm1    : unsigned(4 downto 0) := to_unsigned(23, 5);       -- a cell: pixels - 1
    signal s_wwm1    : unsigned(4 downto 0) := to_unsigned(15, 5);       -- the window summed in it
    signal s_wsx     : std_logic := '1';                                 -- window of 16 pixels (else 8)
    signal s_chm1    : unsigned(4 downto 0) := to_unsigned(23, 5);       -- a cell: lines - 1
    signal s_whm1    : unsigned(4 downto 0) := to_unsigned(15, 5);
    signal s_wsy     : unsigned(2 downto 0) := "100";                    -- window lines = 2 ^ this
    signal s_cw      : unsigned(4 downto 0) := to_unsigned(24, 5);       -- pixels in a cell
    signal s_ch      : unsigned(4 downto 0) := to_unsigned(24, 5);       -- lines in a cell
    signal s_invx    : unsigned(5 downto 0) := to_unsigned(43, 6);       -- pixels to cells: x this >> (8 + s_nx)
    signal s_invy    : unsigned(5 downto 0) := to_unsigned(43, 6);
    signal s_nx      : unsigned(1 downto 0) := "10";
    signal s_ny      : unsigned(1 downto 0) := "10";
    signal s_rmax    : unsigned(5 downto 0) := to_unsigned(44, 6);       -- last store row
    signal s_hl      : unsigned(10 downto 0) := to_unsigned(1080, 11);   -- lines in a field
    signal s_ilc     : std_logic := '0';                                 -- lines twice as tall as pixels are wide
    signal s_cmin    : unsigned(2 downto 0) := to_unsigned(4, 3);        -- half a crease, in quarter pixels
    signal s_wmin    : unsigned(2 downto 0) := to_unsigned(6, 3);        -- half a wire
    signal s_tsc     : unsigned(1 downto 0) := "00";                     -- 1080 / 720 / SD pixel scale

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
    signal s5_y, s5_u, s5_v : unsigned(7 downto 0) := (others => '0');
    type t_syn is array (natural range <>) of std_logic_vector(2 downto 0);
    signal s_sy   : t_syn(1 to 23) := (others => (others => '0'));
    signal s_av   : std_logic_vector(19 downto 1) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';
    signal s_vx   : unsigned(12 downto 0) := (others => '0');
    signal s_vy   : unsigned(18 downto 0) := (others => '0');
    signal s_o1, s_o2 : unsigned(11 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Gather ("cN" = N clocks after a cell's window ends on the line)
    ---------------------------------------------------------------------------
    signal s_gx   : unsigned(4 downto 0) := (others => '0');             -- pixel in the cell
    signal s_gcl  : unsigned(6 downto 0) := (others => '0');             -- cell column
    signal s_ln   : unsigned(4 downto 0) := (others => '0');             -- line in the cell row
    signal s_row  : unsigned(5 downto 0) := (others => '0');
    signal s_rbg  : unsigned(11 downto 0) := (others => '0');            -- the row's place in the luma store
    signal s_cbg  : unsigned(9 downto 0) := (others => '0');             -- and in the chroma store
    signal s_lastl, s_l0, s_inh, s_csl, s_rok : std_logic := '0';
    signal s_yacc : unsigned(11 downto 0) := (others => '0');
    signal s_uacc, s_vacc : unsigned(12 downto 0) := (others => '0');
    signal s_ys, s_us : std_logic_vector(0 to 6) := (others => '0');
    type t_c7 is array (0 to 6) of unsigned(6 downto 0);
    signal s_gc   : t_c7 := (others => (others => '0'));
    signal s_hy, s_hy1, s_hy2, s_hu, s_hu1, s_hu2, s_hv, s_hv1, s_hv2 : unsigned(7 downto 0) := (others => '0');
    signal s_cyq2, s_cyn : unsigned(11 downto 0) := (others => '0');
    signal s_cuq2, s_cun, s_cvq2, s_cvn : unsigned(7 downto 0) := (others => '0');
    signal s_my, s_mu, s_mv : unsigned(7 downto 0) := (others => '0');
    signal s_y8, s_u8, s_v8 : unsigned(7 downto 0) := (others => '0');
    signal s_gain : unsigned(5 downto 0) := to_unsigned(32, 6);
    signal s_ywe, s_cwe : std_logic := '0';
    signal s_ywa  : unsigned(11 downto 0) := (others => '0');
    signal s_ywd  : std_logic_vector(5 downto 0) := (others => '0');
    signal s_cwa  : unsigned(9 downto 0) := (others => '0');
    signal s_cwd  : std_logic_vector(11 downto 0) := (others => '0');
    signal s_prd  : std_logic := '0';                                    -- the gather reads the cell it will write
    signal s_pra  : unsigned(11 downto 0) := (others => '0');
    signal s_prc  : unsigned(9 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- The store's read port (the gather first, then the sequencer)
    ---------------------------------------------------------------------------
    signal s_adr  : unsigned(11 downto 0) := (others => '0');
    signal s_cadr : unsigned(9 downto 0) := (others => '0');
    signal s_yq2  : std_logic_vector(5 downto 0) := (others => '0');
    signal s_cq2  : std_logic_vector(11 downto 0) := (others => '0');
    signal s_rtag : std_logic_vector(1 downto 0) := (others => '0');
    signal s_sval, s_sreq, s_sack : std_logic := '0';
    signal s_sqa  : unsigned(11 downto 0) := (others => '0');
    signal s_sqc  : unsigned(9 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- The sequencer's multiplier and divider
    ---------------------------------------------------------------------------
    signal s_ma   : signed(13 downto 0) := (others => '0');
    signal s_mb   : unsigned(5 downto 0) := (others => '0');
    signal s_mpl, s_mph : signed(16 downto 0) := (others => '0');
    signal s_mp   : signed(19 downto 0) := (others => '0');
    signal s_dgo, s_dbusy : std_logic := '0';
    signal s_dnum, s_dvn, s_dvq : unsigned(16 downto 0) := (others => '0');
    signal s_dden, s_dvd, s_dvr : unsigned(8 downto 0) := (others => '0');
    signal s_dvc  : unsigned(4 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- The sequencer
    ---------------------------------------------------------------------------
    attribute fsm_encoding : string;
    signal s_q    : unsigned(6 downto 0) := (others => '0');
    attribute fsm_encoding of s_q : signal is "none";
    -- the field's geometry
    signal s_pc   : unsigned(10 downto 0) := to_unsigned(683, 11);       -- pitch, 256ths of a cell
    signal s_rc   : unsigned(10 downto 0) := to_unsigned(598, 11);       -- row pitch
    signal s_lim  : unsigned(6 downto 0) := to_unsigned(23, 7);          -- a corner's travel, 32nds of a cell
    signal s_d2   : std_logic := '0';                                    -- corners look two cells apart
    signal s_snap : unsigned(4 downto 0) := (others => '0');
    signal s_fold : unsigned(5 downto 0) := (others => '0');
    signal s_pal  : unsigned(2 downto 0) := (others => '0');
    signal s_lamp : std_logic := '0';
    signal s_ampc : unsigned(5 downto 0) := (others => '0');
    signal s_phx  : unsigned(15 downto 0) := (others => '0');
    signal s_tqn  : unsigned(6 downto 0) := (others => '0');             -- half a gap, quarter pixels
    signal s_gen, s_nft : std_logic := '0';
    signal s_g, s_g0, s_gd : unsigned(3 downto 0) := (others => '0');    -- rows, counted on through the fields
    signal s_n    : unsigned(5 downto 0) := to_unsigned(32, 6);          -- corners in a row
    -- the row
    signal s_j    : unsigned(4 downto 0) := (others => '0');
    signal s_yb   : signed(16 downto 0) := (others => '0');
    signal s_y0u  : signed(13 downto 0) := (others => '0');
    signal s_r0   : signed(7 downto 0) := (others => '0');
    signal s_hrow : unsigned(7 downto 0) := (others => '0');
    signal s_lastrow : std_logic := '0';
    type t_b4 is array (0 to 3) of signed(11 downto 0);
    signal s_bst  : t_b4 := (others => (others => '0'));                 -- the line a row's corners can first be on
    signal s_bgen : std_logic_vector(0 to 3) := (others => '0');
    -- the corner
    signal s_i    : unsigned(4 downto 0) := (others => '0');
    signal s_xbn  : signed(16 downto 0) := (others => '0');
    signal s_x0u  : signed(13 downto 0) := (others => '0');
    signal s_c0   : signed(7 downto 0) := (others => '0');
    signal s_hc   : unsigned(7 downto 0) := (others => '0');
    signal s_islast, s_pin, s_pinx : std_logic := '0';
    signal s_ic   : unsigned(4 downto 0) := (others => '0');
    signal s_cc   : unsigned(3 downto 0) := (others => '0');
    signal s_scol, s_srow : signed(7 downto 0) := (others => '0');
    type t_sr is array (0 to 4) of unsigned(5 downto 0);
    signal s_sr   : t_sr := (others => (others => '0'));
    signal s_gr, s_best : unsigned(6 downto 0) := (others => '0');
    signal s_gk, s_bv : unsigned(3 downto 0) := (others => '0');
    signal s_gv   : std_logic := '0';
    signal s_st   : unsigned(5 downto 0) := (others => '0');
    signal s_dxs, s_dys : signed(8 downto 0) := (others => '0');
    signal s_ox, s_oy, s_bx, s_by : signed(5 downto 0) := (others => '0');
    signal s_tox, s_toy, s_fx, s_fy : signed(6 downto 0) := (others => '0');
    signal s_xu, s_yu : signed(13 downto 0) := (others => '0');
    signal s_xr, s_x0r : signed(12 downto 0) := (others => '0');
    signal s_yr, s_yw, s_pyr : signed(11 downto 0) := (others => '0');
    signal s_l, s_pl : unsigned(5 downto 0) := (others => '0');
    signal s_sgot : std_logic := '0';
    signal s_sdat : std_logic_vector(5 downto 0) := (others => '0');
    signal s_cdat : std_logic_vector(11 downto 0) := (others => '0');
    signal s_cma  : unsigned(9 downto 0) := (others => '0');
    signal s_cmwe, s_ctwe : std_logic := '0';
    signal s_cta, s_ctra : unsigned(6 downto 0) := (others => '0');
    signal s_ctd  : std_logic_vector(15 downto 0) := (others => '0');
    -- the strip
    signal s_k    : unsigned(5 downto 0) := (others => '0');
    signal s_sg   : unsigned(4 downto 0) := (others => '0');
    signal s_top2 : std_logic := '0';
    signal s_wnx  : signed(12 downto 0) := (others => '0');
    signal s_wnl  : std_logic_vector(2 downto 0) := (others => '0');
    signal s_wx0, s_wx1, s_wx2 : signed(12 downto 0) := (others => '0');
    signal s_wy0, s_wy1, s_wy2 : signed(11 downto 0) := (others => '0');
    signal s_wl0, s_wl1, s_wl2 : unsigned(5 downto 0) := (others => '0');
    signal s_ext  : signed(12 downto 0) := (others => '0');
    signal s_eyt, s_eyb : signed(11 downto 0) := (others => '0');
    signal s_dy   : unsigned(7 downto 0) := (others => '0');
    signal s_dneg : std_logic := '0';
    signal s_dl   : signed(4 downto 0) := (others => '0');
    signal s_lit  : signed(9 downto 0) := (others => '0');
    signal s_fu, s_fv : signed(6 downto 0) := (others => '0');
    signal s_cg   : unsigned(5 downto 0) := (others => '0');             -- camera strength x the palette's colour
    signal s_tph  : unsigned(7 downto 0) := (others => '0');
    signal s_osel : std_logic := '0';
    signal s_pp   : signed(13 downto 0) := (others => '0');
    signal s_qq   : signed(12 downto 0) := (others => '0');
    signal s_lmb  : unsigned(6 downto 0) := (others => '0');
    signal s_bcur, s_bprev : signed(11 downto 0) := (others => '0');
    signal s_fca  : unsigned(11 downto 0);
    signal s_fcd  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_fcwe, s_eywe, s_olwe : std_logic := '0';
    signal s_m    : signed(11 downto 0) := (others => '0');
    signal s_nn   : unsigned(7 downto 0) := (others => '0');
    signal s_xi   : unsigned(19 downto 0) := (others => '0');
    signal s_ytr, s_ybr : unsigned(7 downto 0) := (others => '0');
    signal s_xreq, s_xack : std_logic := '0';
    signal s_xqa, s_olwa : unsigned(7 downto 0) := (others => '0');
    signal s_olwd : std_logic_vector(31 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Lines: the mesh in use, and the pass that makes a line's two lists
    ---------------------------------------------------------------------------
    signal s_jp, s_run, s_first, s_nfa, s_dgen, s_jmp, s_pdone : std_logic := '0';
    signal s_dd, s_dn : unsigned(3 downto 0) := (others => '0');          -- the row whose corners the line has reached
    signal s_ycur, s_yp, s_yn : signed(11 downto 0) := (others => '0');
    signal s_bsu, s_bsl : signed(11 downto 0) := (others => '0');
    signal s_nd   : unsigned(5 downto 0) := to_unsigned(32, 6);
    signal s_kmx  : unsigned(5 downto 0) := to_unsigned(62, 6);
    signal s_tq, s_tlq : unsigned(6 downto 0) := (others => '0');
    signal s_gapm : std_logic := '0';
    signal s_ls   : unsigned(2 downto 0) := (others => '0');
    signal s_lb, s_lph, s_lstr : std_logic := '0';
    signal s_le   : unsigned(5 downto 0) := (others => '0');
    signal s_lwt  : unsigned(3 downto 0) := (others => '0');
    signal s_lu, s_ll : unsigned(7 downto 0) := (others => '0');
    signal s_tv, s_ts, s_tend : std_logic_vector(0 to 5) := (others => '0');
    type t_e6 is array (0 to 5) of unsigned(5 downto 0);
    signal s_te   : t_e6 := (others => (others => '0'));
    signal s_xra  : unsigned(7 downto 0) := (others => '0');
    signal s_xm2  : std_logic_vector(31 downto 0) := (others => '0');
    signal s_ey2  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_c3x  : unsigned(19 downto 0) := (others => '0');
    signal s_c3f  : std_logic := '0';
    signal s_c3k  : unsigned(1 downto 0) := (others => '0');
    signal s_c4x  : unsigned(10 downto 0) := (others => '0');
    signal s_c4n  : unsigned(6 downto 0) := (others => '0');
    signal s_bq   : signed(11 downto 0) := (others => '0');
    signal s_bsel : unsigned(1 downto 0) := (others => '0');
    signal s_lw   : std_logic := '0';
    signal s_lwa  : unsigned(7 downto 0) := (others => '0');
    signal s_lwd  : std_logic_vector(31 downto 0) := (others => '0');
    signal s_xmwe : std_logic := '0';
    signal s_xmwa : unsigned(7 downto 0) := (others => '0');
    signal s_xmwd : std_logic_vector(31 downto 0) := (others => '0');
    signal s_liwe : std_logic := '0';
    signal s_liwa : unsigned(7 downto 0) := (others => '0');
    signal s_liwd : std_logic_vector(31 downto 0) := (others => '0');
    signal s_lidx : unsigned(5 downto 0) := (others => '0');
    signal s_llast : unsigned(10 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Pixels: two walkers, two outlines (pixel at t16)
    ---------------------------------------------------------------------------
    signal s_px   : unsigned(10 downto 0) := (others => '0');
    signal s_dc   : unsigned(3 downto 0) := (others => '0');
    signal s_ylm  : signed(11 downto 0) := (others => '0');
    signal s_bank, s_lv : std_logic := '0';
    signal s_lia  : unsigned(7 downto 0) := (others => '0');
    signal s_ola  : unsigned(7 downto 0) := (others => '0');
    type t_a11 is array (0 to 1) of unsigned(10 downto 0);
    type t_a8  is array (0 to 1) of unsigned(7 downto 0);
    type t_a7  is array (0 to 1) of unsigned(6 downto 0);
    type t_a6  is array (0 to 1) of unsigned(5 downto 0);
    type t_a5  is array (0 to 1) of unsigned(4 downto 0);
    type t_s20 is array (0 to 1) of signed(19 downto 0);
    type t_s12 is array (0 to 1) of signed(11 downto 0);
    type t_s10 is array (0 to 1) of signed(9 downto 0);
    type t_v32 is array (0 to 1) of std_logic_vector(31 downto 0);
    type t_v4  is array (0 to 1) of std_logic_vector(3 downto 0);
    signal w_rv, w_r2v, w_t0, w_t1, w_zn, w_za : std_logic_vector(0 to 1) := (others => '0');
    signal w_xi, w_x2 : t_a11 := (others => (others => '0'));
    signal w_f, w_f2, w_fo, w_fp, w_ptr : t_a6 := (others => (others => '0'));
    signal w_l, w_l2 : t_a8 := (others => (others => '0'));
    signal w_gc, w_hh : t_a7 := (others => (others => '0'));
    signal d_cv, d_nv, d_bel, d_az, d_bz : std_logic_vector(0 to 1) := (others => '0');
    signal d_t    : t_v4 := (others => (others => '0'));
    signal d_ptr  : t_a5 := (others => (others => '0'));
    signal d_raw  : t_v32 := (others => (others => '0'));
    signal d_pe   : t_s12 := (others => (others => '0'));
    signal d_e, d_nb : t_s20 := (others => (others => '0'));
    signal d_s, d_ns : t_s10 := (others => (others => '0'));
    signal d_xe, d_nxe : t_a11 := (others => (others => '0'));

    ---------------------------------------------------------------------------
    -- Draw
    ---------------------------------------------------------------------------
    signal s_fra  : unsigned(7 downto 0) := (others => '0');
    signal s_fc2  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_cz, s_cz1, s_cz2 : std_logic_vector(1 downto 0) := (others => '0');
    signal s21_y, s21_u, s21_v, s22_y, s22_u, s22_v : unsigned(9 downto 0) := (others => '0');
    signal s23_y, s23_u, s23_v, s23_py, s23_pu, s23_pv : unsigned(9 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Controls
    ---------------------------------------------------------------------------
    signal s_nf   : unsigned(3 downto 0) := (others => '0');
    signal s_h1, s_h2, s_h3, s_h4, s_h5, s_h6, s_h12 : unsigned(9 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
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
                    s_cwm1 <= to_unsigned(8, 5);  s_wwm1 <= to_unsigned(7, 5);  s_wsx <= '0';
                    s_cw <= to_unsigned(9, 5);  s_invx <= to_unsigned(57, 6); s_nx <= "01";
                    s_cmin <= to_unsigned(2, 3); s_wmin <= to_unsigned(3, 3); s_tsc <= "10";
                    s_rmax <= to_unsigned(47, 6);
                when 5 | 6 | 14 =>
                    s_vstep_x <= "011"; s_wm1 <= to_unsigned(1279, 11);
                    s_cwm1 <= to_unsigned(15, 5); s_wwm1 <= to_unsigned(15, 5); s_wsx <= '1';
                    s_cw <= to_unsigned(16, 5); s_invx <= to_unsigned(32, 6); s_nx <= "01";
                    s_cmin <= to_unsigned(3, 3); s_wmin <= to_unsigned(4, 3); s_tsc <= "01";
                    s_rmax <= to_unsigned(44, 6);
                when others =>
                    s_vstep_x <= "010"; s_wm1 <= to_unsigned(1919, 11);
                    s_cwm1 <= to_unsigned(23, 5); s_wwm1 <= to_unsigned(15, 5); s_wsx <= '1';
                    s_cw <= to_unsigned(24, 5); s_invx <= to_unsigned(43, 6); s_nx <= "10";
                    s_cmin <= to_unsigned(4, 3); s_wmin <= to_unsigned(6, 3); s_tsc <= "00";
                    s_rmax <= to_unsigned(44, 6);
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 =>                                                               -- 480i
                    s_chm1 <= to_unsigned(4, 5);  s_whm1 <= to_unsigned(3, 5);  s_wsy <= "010";
                    s_ch <= to_unsigned(5, 5);  s_invy <= to_unsigned(51, 6); s_ny <= "00";
                    s_hl <= to_unsigned(240, 11); s_ilc <= '1';
                when 4 =>                                                               -- 480p
                    s_chm1 <= to_unsigned(9, 5);  s_whm1 <= to_unsigned(7, 5);  s_wsy <= "011";
                    s_ch <= to_unsigned(10, 5); s_invy <= to_unsigned(51, 6); s_ny <= "01";
                    s_hl <= to_unsigned(480, 11); s_ilc <= '0';
                when 8 =>                                                               -- 576i
                    s_chm1 <= to_unsigned(5, 5);  s_whm1 <= to_unsigned(3, 5);  s_wsy <= "010";
                    s_ch <= to_unsigned(6, 5);  s_invy <= to_unsigned(43, 6); s_ny <= "00";
                    s_hl <= to_unsigned(288, 11); s_ilc <= '1';
                when 12 =>                                                              -- 576p
                    s_chm1 <= to_unsigned(11, 5); s_whm1 <= to_unsigned(7, 5);  s_wsy <= "011";
                    s_ch <= to_unsigned(12, 5); s_invy <= to_unsigned(43, 6); s_ny <= "01";
                    s_hl <= to_unsigned(576, 11); s_ilc <= '0';
                when 5 | 6 | 14 =>                                                      -- 720p
                    s_chm1 <= to_unsigned(15, 5); s_whm1 <= to_unsigned(15, 5); s_wsy <= "100";
                    s_ch <= to_unsigned(16, 5); s_invy <= to_unsigned(32, 6); s_ny <= "01";
                    s_hl <= to_unsigned(720, 11); s_ilc <= '0';
                when 1 | 2 | 10 =>                                                      -- 1080i
                    s_chm1 <= to_unsigned(11, 5); s_whm1 <= to_unsigned(7, 5);  s_wsy <= "011";
                    s_ch <= to_unsigned(12, 5); s_invy <= to_unsigned(43, 6); s_ny <= "01";
                    s_hl <= to_unsigned(540, 11); s_ilc <= '1';
                when others =>                                                          -- 1080p
                    s_chm1 <= to_unsigned(23, 5); s_whm1 <= to_unsigned(15, 5); s_wsy <= "100";
                    s_ch <= to_unsigned(24, 5); s_invy <= to_unsigned(43, 6); s_ny <= "10";
                    s_hl <= to_unsigned(1080, 11); s_ilc <= '0';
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
    -- Input side: latch, field detect, 8-bit luma and chroma (or the Osc source)
    ---------------------------------------------------------------------------
    p_in : process(clk)
        variable v_go : std_logic;
        variable v_xp, v_yi, v_u1, v_u2 : unsigned(11 downto 0);
        variable v_t1, v_t4, v_t5 : unsigned(7 downto 0);
        variable v_t2 : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            -- t1: input latch (U/V swapped here and again at the output)
            s1_y  <= unsigned(data_in.y);
            s1_u  <= unsigned(data_in.v);
            s1_v  <= unsigned(data_in.u);
            s_sy(1) <= data_in.field_n & data_in.vsync_n & data_in.hsync_n;
            for i in 2 to 23 loop
                s_sy(i) <= s_sy(i - 1);
            end loop;
            s_av <= s_av(18 downto 1) & g_avid;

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

            -- virtual coordinates (1080-line units; x in half units) for the Osc source, one clock ahead of g_avid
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
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    p_rsy : process(clk)
    begin
        if rising_edge(clk) then
            if s_ywe = '1' then
                r_sy(to_integer(s_ywa)) <= s_ywd;
            end if;
            s_yq <= r_sy(to_integer(s_adr));
        end if;
    end process;

    p_rsc : process(clk)
    begin
        if rising_edge(clk) then
            if s_cwe = '1' then
                r_sc(to_integer(s_cwa)) <= s_cwd;
            end if;
            s_cq <= r_sc(to_integer(s_cadr));
        end if;
    end process;

    p_rcy : process(clk)
    begin
        if rising_edge(clk) then
            if s_ys(3) = '1' then
                r_cy(to_integer('0' & s_gc(3))) <= "0000" & std_logic_vector(s_cyn);
            end if;
            s_cyq <= r_cy(to_integer('0' & s_gc(0)));
        end if;
    end process;

    p_rcc : process(clk)
    begin
        if rising_edge(clk) then
            if s_us(3) = '1' and s_row(0) = '0' then
                r_cc(to_integer("00" & s_gc(3)(6 downto 1))) <= std_logic_vector(s_cun) & std_logic_vector(s_cvn);
            end if;
            s_ccq <= r_cc(to_integer("00" & s_gc(0)(6 downto 1)));
        end if;
    end process;

    p_rcm : process(clk)
    begin
        if rising_edge(clk) then
            if s_cmwe = '1' then
                r_cm(to_integer(s_cma)) <= std_logic_vector(s_ox) & std_logic_vector(s_oy);
            end if;
            s_cmq <= r_cm(to_integer(s_cma));
        end if;
    end process;

    p_rct : process(clk)
    begin
        if rising_edge(clk) then
            if s_ctwe = '1' then
                r_ct(to_integer('0' & s_cta)) <= s_ctd;
            end if;
            s_ctq <= r_ct(to_integer('0' & s_ctra));
        end if;
    end process;

    p_rxm : process(clk)
    begin
        if rising_edge(clk) then
            if s_xmwe = '1' then
                r_xm(to_integer(s_xmwa)) <= s_xmwd;
            end if;
            s_xmq <= r_xm(to_integer(s_xra));
        end if;
    end process;

    p_rey : process(clk)
    begin
        if rising_edge(clk) then
            if s_eywe = '1' then
                r_ey(to_integer(s_xqa)) <= std_logic_vector(s_ytr) & std_logic_vector(s_ybr);
            end if;
            s_eyq <= r_ey(to_integer(s_xra));
        end if;
    end process;

    p_rli : process(clk)
    begin
        if rising_edge(clk) then
            if s_liwe = '1' then
                r_li(to_integer(s_liwa)) <= s_liwd;
            end if;
            s_liq <= r_li(to_integer(s_lia));
        end if;
    end process;

    p_rfc : process(clk)
    begin
        if rising_edge(clk) then
            if s_fcwe = '1' then
                r_fc(to_integer(s_g(1 downto 0) & (s_k - 2))) <= s_fcd;
            end if;
            s_fcq <= r_fc(to_integer(s_fra));
        end if;
    end process;

    p_rol : process(clk)
    begin
        if rising_edge(clk) then
            if s_olwe = '1' then
                r_ol(to_integer(s_olwa)) <= s_olwd;
            end if;
            s_olq <= r_ol(to_integer(s_ola));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Gather: cell means of this field into the store
    ---------------------------------------------------------------------------
    p_gat : process(clk)
        variable v_ls  : std_logic;
        variable v_inw : boolean;
        variable v_ya  : unsigned(11 downto 0);
        variable v_ua, v_va : unsigned(12 downto 0);
        variable v_s12 : unsigned(11 downto 0);
        variable v_s8  : unsigned(7 downto 0);
        variable v_e   : signed(8 downto 0);
        variable v_q   : signed(15 downto 0);
        variable v_r   : signed(11 downto 0);
        variable v_d, v_c : signed(9 downto 0);
        variable v_n6  : unsigned(5 downto 0);
        variable v_e7  : signed(6 downto 0);
        variable v_t9  : unsigned(8 downto 0);
        variable v_n8, v_e8 : signed(7 downto 0);
        variable v_c6  : signed(5 downto 0);
        variable v_o6  : signed(5 downto 0);
    begin
        if rising_edge(clk) then
            v_ls := g_avid and not s_av(1);

            -- lines and rows
            if s_ln = s_chm1 then s_lastl <= '1'; else s_lastl <= '0'; end if;
            if s_ln = 0 then s_l0 <= '1'; else s_l0 <= '0'; end if;
            if s_ln <= s_whm1 then s_inh <= '1'; else s_inh <= '0'; end if;
            if s_row <= s_rmax then s_rok <= '1'; else s_rok <= '0'; end if;
            -- chroma is summed on four of the window's lines
            case to_integer(s_wsy) is
                when 2      => s_csl <= '1';
                when 3      => s_csl <= not s_ln(0);
                when others => s_csl <= not (s_ln(0) or s_ln(1));
            end case;
            if v_ls = '1' then
                s_gx  <= (others => '0');
                s_gcl <= (others => '0');
                if s_nav(10) = '1' then
                    s_ln  <= (others => '0');
                    s_row <= (others => '0');
                    s_rbg <= (others => '0');
                    s_cbg <= (others => '0');
                elsif s_ln = s_chm1 then
                    s_ln  <= (others => '0');
                    s_row <= s_row + 1;
                    s_rbg <= s_rbg + 80;
                    if s_row(0) = '1' then
                        s_cbg <= s_cbg + 40;
                    end if;
                else
                    s_ln <= s_ln + 1;
                end if;
            end if;

            -- c0: sums along the line over the cell's window (chroma over the windows of a pair of cells)
            s_ys <= '0' & s_ys(0 to 5);
            s_us <= '0' & s_us(0 to 5);
            if s_av(1) = '1' then
                v_inw := s_gx <= s_wwm1;
                if s_gx = 0 then
                    v_ya := resize(s5_y, 12);
                else
                    v_ya := s_yacc + resize(s5_y, 12);
                end if;
                if s_gx = 0 and s_gcl(0) = '0' then
                    v_ua := resize(s5_u, 13);
                    v_va := resize(s5_v, 13);
                else
                    v_ua := s_uacc + resize(s5_u, 13);
                    v_va := s_vacc + resize(s5_v, 13);
                end if;
                if v_inw then
                    s_yacc <= v_ya;
                    s_uacc <= v_ua;
                    s_vacc <= v_va;
                end if;
                if s_gx = s_wwm1 then
                    s_ys(0) <= '1';
                    s_gc(0) <= s_gcl;
                    if s_wsx = '1' then
                        s_hy <= v_ya(11 downto 4);
                    else
                        s_hy <= v_ya(10 downto 3);
                    end if;
                    if s_gcl(0) = '1' then
                        s_us(0) <= '1';
                        if s_wsx = '1' then
                            s_hu <= v_ua(12 downto 5);  s_hv <= v_va(12 downto 5);
                        else
                            s_hu <= v_ua(11 downto 4);  s_hv <= v_va(11 downto 4);
                        end if;
                    end if;
                end if;
                if s_gx = s_cwm1 then
                    s_gx  <= (others => '0');
                    s_gcl <= s_gcl + 1;
                else
                    s_gx <= s_gx + 1;
                end if;
            end if;

            -- c1 .. c3: column sums over the window's lines (memory out c1, re-registered c2, added c3,
            -- written back c4). Chroma sums are made on even rows and kept through the odd row
            for i in 1 to 6 loop
                s_gc(i) <= s_gc(i - 1);
            end loop;
            s_hy1 <= s_hy; s_hy2 <= s_hy1;
            s_hu1 <= s_hu; s_hu2 <= s_hu1;
            s_hv1 <= s_hv; s_hv2 <= s_hv1;
            s_cyq2 <= unsigned(s_cyq(11 downto 0));
            s_cuq2 <= unsigned(s_ccq(15 downto 8));
            s_cvq2 <= unsigned(s_ccq(7 downto 0));
            if s_l0 = '1' then v_s12 := (others => '0'); else v_s12 := s_cyq2; end if;
            if s_inh = '1' then v_s12 := v_s12 + resize(s_hy2, 12); end if;
            s_cyn <= v_s12;
            if s_row(0) = '1' then
                s_cun <= s_cuq2;
                s_cvn <= s_cvq2;
            else
                if s_l0 = '1' then v_s8 := (others => '0'); else v_s8 := s_cuq2; end if;
                if s_inh = '1' and s_csl = '1' then v_s8 := v_s8 + resize(s_hu2(7 downto 2), 8); end if;
                s_cun <= v_s8;
                if s_l0 = '1' then v_s8 := (others => '0'); else v_s8 := s_cvq2; end if;
                if s_inh = '1' and s_csl = '1' then v_s8 := v_s8 + resize(s_hv2(7 downto 2), 8); end if;
                s_cvn <= v_s8;
            end if;

            -- c3: ask for the cell's stored values (they arrive at c6)
            s_prd <= s_ys(2) and s_lastl;
            s_pra <= s_rbg + resize(s_gc(2), 12);
            s_prc <= s_cbg + resize(s_gc(2)(6 downto 1), 10);

            -- c4: the cell's mean
            case to_integer(s_wsy) is
                when 2      => s_my <= s_cyn(9 downto 2);
                when 3      => s_my <= s_cyn(10 downto 3);
                when others => s_my <= s_cyn(11 downto 4);
            end case;
            s_mu <= s_cun;
            s_mv <= s_cvn;

            -- c5: the means as they are (camera strength is applied to the faces, not here)
            s_y8 <= s_my;
            s_u8 <= s_mu;
            s_v8 <= s_mv;

            -- c7: into the store on the row's last line (chroma on the last line of odd rows). The stored
            -- value stays while the new mean is within half a step outside its own step
            v_e7 := signed('0' & s_y8(7 downto 2)) - signed('0' & unsigned(s_yq2));
            if v_e7 = 0 or (v_e7 = -1 and s_y8(1) = '1') or (v_e7 = 1 and s_y8(1) = '0') then
                v_n6 := unsigned(s_yq2);
            else
                v_n6 := s_y8(7 downto 2);
            end if;
            s_ywe <= s_ys(6) and s_lastl and s_rok;
            s_ywa <= s_rbg + resize(s_gc(6), 12);
            s_ywd <= std_logic_vector(v_n6);

            s_cwe <= s_us(6) and s_lastl and s_row(0) and s_rok;
            s_cwa <= s_cbg + resize(s_gc(6)(6 downto 1), 10);
            v_o6  := signed(s_cq2(11 downto 6));
            v_t9  := resize(s_u8, 9) + 2;
            v_n8  := signed('0' & v_t9(8 downto 2)) - 32;
            v_e8  := v_n8 - resize(v_o6, 8);
            if v_e8 = 0 or (v_e8 = -1 and v_t9(1) = '1') or (v_e8 = 1 and v_t9(1) = '0') then
                v_c6 := v_o6;
            elsif v_n8 > 31 then
                v_c6 := to_signed(31, 6);
            else
                v_c6 := v_n8(5 downto 0);
            end if;
            s_cwd(11 downto 6) <= std_logic_vector(v_c6);
            v_o6  := signed(s_cq2(5 downto 0));
            v_t9  := resize(s_v8, 9) + 2;
            v_n8  := signed('0' & v_t9(8 downto 2)) - 32;
            v_e8  := v_n8 - resize(v_o6, 8);
            if v_e8 = 0 or (v_e8 = -1 and v_t9(1) = '1') or (v_e8 = 1 and v_t9(1) = '0') then
                v_c6 := v_o6;
            elsif v_n8 > 31 then
                v_c6 := to_signed(31, 6);
            else
                v_c6 := v_n8(5 downto 0);
            end if;
            s_cwd(5 downto 0) <= std_logic_vector(v_c6);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The store's read port. The gather's read comes first; the sequencer's
    -- waits for it, and for the clock in which the gather writes
    ---------------------------------------------------------------------------
    p_sport : process(clk)
    begin
        if rising_edge(clk) then
            s_rtag <= s_rtag(0) & '0';
            if s_prd = '1' then
                s_adr  <= s_pra;
                s_cadr <= s_prc;
            elsif s_sreq /= s_sack and s_ys(6) = '0' then
                s_adr  <= s_sqa;
                s_cadr <= s_sqc;
                s_sack <= s_sreq;
                s_rtag(0) <= '1';
            end if;
            s_yq2  <= s_yq;
            s_cq2  <= s_cq;
            s_sval <= s_rtag(1);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The sequencer's multiplier (operands set in state n, product read in n + 3)
    -- and divider (17 steps)
    ---------------------------------------------------------------------------
    p_mul : process(clk)
    begin
        if rising_edge(clk) then
            s_mpl <= f_mul(s_ma, s_mb(2 downto 0));
            s_mph <= f_mul(s_ma, s_mb(5 downto 3));
            s_mp  <= resize(s_mpl, 20) + shift_left(resize(s_mph, 20), 3);
        end if;
    end process;

    p_div : process(clk)
        variable v_r : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            if s_dgo = '1' then
                s_dvn   <= s_dnum;
                s_dvd   <= s_dden;
                s_dvr   <= (others => '0');
                s_dvq   <= (others => '0');
                s_dvc   <= to_unsigned(17, 5);
                s_dbusy <= '1';
            elsif s_dbusy = '1' then
                v_r := s_dvr & s_dvn(16);
                s_dvn <= s_dvn(15 downto 0) & '0';
                if v_r >= resize(s_dvd, 10) then
                    v_r   := v_r - resize(s_dvd, 10);
                    s_dvq <= s_dvq(15 downto 0) & '1';
                else
                    s_dvq <= s_dvq(15 downto 0) & '0';
                end if;
                s_dvr <= v_r(8 downto 0);
                s_dvc <= s_dvc - 1;
                if s_dvc = 1 then
                    s_dbusy <= '0';
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Sequencer: the mesh, a row of corners at a time, then the strip between
    -- that row and the one before
    ---------------------------------------------------------------------------
    -- the store cell at the sequencer's row and column
    s_fca <= f_cell(s_srow, s_scol, s_rmax);

    p_seq : process(clk)
        variable v_d4  : signed(3 downto 0);
        variable v_sn  : unsigned(10 downto 0);
        variable v_p3  : unsigned(12 downto 0);
        variable v_p   : unsigned(13 downto 0);
        variable v_t8  : unsigned(7 downto 0);
        variable v_y0  : signed(13 downto 0);
        variable v_b   : signed(11 downto 0);
        variable v_xb  : signed(16 downto 0);
        variable v_c0  : signed(7 downto 0);
        variable v_pin : std_logic;
        variable v_v, v_a, v_bb, v_c, v_e6 : unsigned(5 downto 0);
        variable v_g1, v_g2 : unsigned(5 downto 0);
        variable v_gq  : unsigned(3 downto 0);
        variable v_st  : signed(9 downto 0);
        variable v_kx  : signed(8 downto 0);
        variable v_tx  : signed(13 downto 0);
        variable v_o   : signed(14 downto 0);
        variable v_f8  : signed(7 downto 0);
        variable v_l6  : unsigned(5 downto 0);
        variable v_y12 : signed(11 downto 0);
        variable v_top, v_h : std_logic;
        variable v_xt, v_xbm : signed(12 downto 0);
        variable v_yt, v_ybm : signed(11 downto 0);
        variable v_dx  : signed(13 downto 0);
        variable v_ax  : unsigned(13 downto 0);
        variable v_dy  : signed(12 downto 0);
        variable v_ay  : unsigned(12 downto 0);
        variable v_gx  : signed(14 downto 0);
        variable v_gy  : signed(13 downto 0);
        variable v_dl  : signed(6 downto 0);
        variable v_cq  : unsigned(11 downto 0);
        variable v_y8  : signed(13 downto 0);
        variable v_yy  : unsigned(7 downto 0);
        variable v_yo  : unsigned(8 downto 0);
        variable v_cu, v_cv : signed(7 downto 0);
        variable v_q   : unsigned(16 downto 0);
        variable v_n   : signed(12 downto 0);
        variable v_x20 : signed(19 downto 0);
        variable v_r13 : signed(12 downto 0);
        variable v_ys  : signed(12 downto 0);
        variable v_sl  : signed(9 downto 0);
        variable v_xe  : unsigned(10 downto 0);
        variable v_pp  : signed(13 downto 0);
        variable v_sx  : signed(12 downto 0);
        variable v_sy  : signed(11 downto 0);
        variable v_la  : unsigned(5 downto 0);
        variable v_d5  : signed(4 downto 0);
        variable v_e7  : signed(6 downto 0);
        variable v_k14, v_t14 : signed(13 downto 0);
        variable v_qq  : signed(12 downto 0);
        variable v_ap  : unsigned(13 downto 0);
        variable v_aq  : unsigned(12 downto 0);
        variable v_p9, v_q9 : unsigned(8 downto 0);
        variable v_d8  : unsigned(7 downto 0);
        variable v_g12 : signed(11 downto 0);
        variable v_yof : unsigned(8 downto 0);
        variable v_hf  : std_logic;
        variable v_uo, v_vo : signed(7 downto 0);
    begin
        if rising_edge(clk) then
            s_ctwe <= '0';
            s_cmwe <= '0';
            s_eywe <= '0';
            s_fcwe <= '0';
            s_olwe <= '0';
            s_dgo  <= '0';
            if s_sval = '1' then
                s_sgot <= '1';
                s_sdat <= s_yq2;
                s_cdat <= s_cq2;
            end if;
            -- the scan's second step: keep the strongest
            if s_gv = '1' and s_gr > s_best then
                s_best <= s_gr;
                s_bv   <= (s_gk(3 downto 2) - 1) & (s_gk(1 downto 0) - 1);
            end if;
            s_gv <= '0';

            -- the two differences every slope is made from: the newest corner against the one before it
            -- (an edge) or the one before that (the outline's segment)
            if s_osel = '1' then
                v_sx := s_wx0; v_sy := s_wy0;
            else
                v_sx := s_wx1; v_sy := s_wy1;
            end if;
            -- (kept in registers: the corners and the choice stand a clock before a state reads them)
            s_pp <= resize(s_wx2, 14) - resize(v_sx, 14);
            s_qq <= resize(s_wy2, 13) - resize(v_sy, 13);
            v_pp := s_pp;
            v_qq := s_qq;
            if v_pp < 0 then v_ap := unsigned(-v_pp); else v_ap := unsigned(v_pp); end if;
            if v_qq < 0 then v_aq := unsigned(-v_qq); else v_aq := unsigned(v_qq); end if;
            if v_ap > 511 then v_p9 := to_unsigned(511, 9); else v_p9 := v_ap(8 downto 0); end if;
            if v_aq > 511 then v_q9 := to_unsigned(511, 9); else v_q9 := v_aq(8 downto 0); end if;

            if s_fld = '1' and s_nft = s_nfa then
                -- a field has ended and the next one's mesh was never begun: start over
                s_q <= to_unsigned(0, 7);
            else
                case to_integer(s_q) is
                    -----------------------------------------------------------
                    -- a new field
                    -----------------------------------------------------------
                    when 0 =>
                        s_pc <= to_unsigned(683, 11) + resize(s_h12, 11);
                        s_q  <= to_unsigned(1, 7);
                    when 1 =>
                        s_rc  <= s_pc - resize(s_pc(10 downto 3), 11);
                        s_lim <= resize(s_pc(10 downto 5), 7) + resize(s_pc(10 downto 8), 7);
                        s_lmb <= resize(s_pc(10 downto 5), 7) + resize(s_pc(10 downto 6), 7) + resize(s_pc(10 downto 7), 7);
                        if s_pc >= 853 then s_d2 <= '1'; else s_d2 <= '0'; end if;
                        s_pal  <= s_h5(9 downto 7);
                        s_lamp <= s_sw(2);
                        -- the faces' width in 1080-line pixels (3 / 32 of the pitch) x Apart
                        v_p3 := resize(s_pc & '0', 13) + resize(s_pc, 13);
                        s_ma <= signed(resize(v_p3(12 downto 5), 14));
                        s_mb <= s_h3(9 downto 4);
                        s_q  <= to_unsigned(2, 7);
                    when 2 =>
                        -- the wobble: an eighth of the pitch, fading in over Speed's first quarter
                        s_ma <= signed(resize(s_pc(10 downto 5), 14));
                        if s_h4 >= 256 then
                            s_mb <= to_unsigned(32, 6);
                        else
                            s_mb <= resize(s_h4(7 downto 3), 6);
                        end if;
                        s_q  <= to_unsigned(3, 7);
                    when 3 =>
                        s_ma <= signed(resize(s_h4(9 downto 2), 14));
                        s_mb <= resize(s_fstep, 6);
                        s_q  <= to_unsigned(4, 7);
                    when 4 =>
                        v_p  := unsigned(s_mp(13 downto 0));
                        v_p  := shift_right(v_p, 1) + shift_right(v_p, 3);
                        v_t8 := v_p(13 downto 6);
                        case s_tsc is
                            when "00"   => s_tqn <= v_t8(6 downto 0);
                            when "01"   => s_tqn <= resize(v_t8(7 downto 1), 7) + resize(v_t8(7 downto 3), 7) + resize(v_t8(7 downto 5), 7);
                            when others => s_tqn <= resize(v_t8(7 downto 2), 7) + resize(v_t8(7 downto 3), 7);
                        end case;
                        -- Snap and Fold, each x the camera's strength
                        v_sn := resize(s_h1, 11) + 32;
                        s_ma <= signed(resize(v_sn(10 downto 6), 14));
                        s_mb <= s_gain;
                        s_q  <= to_unsigned(5, 7);
                    when 5 =>
                        s_ampc <= unsigned(s_mp(10 downto 5));
                        s_ma   <= signed(resize(s_h2(9 downto 4), 14));
                        s_mb   <= s_gain;
                        s_q    <= to_unsigned(6, 7);
                    when 6 =>
                        s_phx  <= s_phx + unsigned(s_mp(15 downto 0));
                        s_j    <= (others => '0');
                        s_yb   <= not signed(resize(s_rc, 17));
                        s_hrow <= (others => '0');
                        s_gen  <= not s_gen;
                        s_nft  <= not s_nft;
                        s_g    <= s_g + 1;
                        s_g0   <= s_g + 1;
                        -- the colour's gain: the camera's strength x the palette's
                        case to_integer(s_pal) is
                            when 0 | 4  => s_cg <= '0' & s_gain(5 downto 1);
                            when 1      => s_cg <= s_gain;
                            when 3      => s_cg <= "000" & s_gain(5 downto 3);
                            when 5      => s_cg <= s_gain + ('0' & s_gain(5 downto 1));
                            when others => s_cg <= (others => '0');
                        end case;
                        s_q    <= to_unsigned(7, 7);
                    when 7 =>
                        s_snap <= unsigned(s_mp(9 downto 5));
                        s_q    <= to_unsigned(8, 7);
                    when 8 =>
                        s_fold <= unsigned(s_mp(10 downto 5));
                        s_q    <= to_unsigned(10, 7);

                    -----------------------------------------------------------
                    -- a row: wait until its strip's slot is free, then its first line
                    -----------------------------------------------------------
                    when 10 =>
                        -- (a field's first row makes no strip, so it may start a row earlier)
                        v_d4 := signed(s_g - s_dd);
                        if v_d4 <= 2 or (v_d4 = 3 and s_j = 0) then
                            s_q <= to_unsigned(11, 7);
                        end if;
                    when 11 =>
                        v_y0  := resize(shift_right(s_yb, 3), 14);
                        s_y0u <= v_y0;
                        s_xbn <= not signed(resize(s_pc, 17));
                        s_i   <= (others => '0');
                        s_hc  <= s_hrow;
                        s_ma  <= v_y0 - signed(resize(s_lmb, 14));
                        s_mb  <= resize(s_ch, 6);
                        if s_d2 = '0' then v_k14 := to_signed(-48, 14); else v_k14 := to_signed(-96, 14); end if;
                        v_t14 := v_y0 + v_k14;
                        s_r0  <= v_t14(12 downto 5);
                        s_q   <= to_unsigned(12, 7);
                    when 12 =>
                        s_q <= to_unsigned(13, 7);
                    when 13 =>
                        s_q <= to_unsigned(14, 7);
                    when 14 =>
                        v_b := resize(shift_right(s_mp, 5), 12) - 1;
                        s_bst(to_integer(s_g(1 downto 0)))  <= v_b;
                        s_bcur <= v_b;
                        s_bgen(to_integer(s_g(1 downto 0))) <= s_gen;
                        if v_b >= signed(resize(s_hl, 12)) then
                            s_lastrow <= '1';
                        else
                            s_lastrow <= '0';
                        end if;
                        s_q <= to_unsigned(20, 7);

                    -----------------------------------------------------------
                    -- a corner
                    -----------------------------------------------------------
                    when 20 =>
                        if s_j(0) = '1' then
                            v_xb := s_xbn + signed(resize(s_pc(10 downto 1), 17));
                        else
                            v_xb := s_xbn;
                        end if;
                        s_x0u <= resize(shift_right(v_xb, 3), 14);
                        v_pin := '0';
                        if s_i = 0 or s_xbn >= 20480 then
                            v_pin := '1';
                        end if;
                        if s_xbn >= 20480 then s_islast <= '1'; else s_islast <= '0'; end if;
                        s_pin  <= v_pin;
                        if s_i = 1 and s_j(0) = '0' then
                            s_pinx <= '1';
                        else
                            s_pinx <= v_pin;
                        end if;
                        s_cma  <= s_j & s_i;
                        s_q    <= to_unsigned(21, 7);
                    when 21 =>
                        if s_d2 = '0' then v_k14 := to_signed(-48, 14); else v_k14 := to_signed(-96, 14); end if;
                        v_t14 := s_x0u + v_k14;
                        v_c0  := v_t14(12 downto 5);
                        s_c0   <= v_c0;
                        s_scol <= v_c0;
                        s_srow <= s_r0;
                        s_ic   <= (others => '0');
                        s_cc   <= (others => '0');
                        s_best <= (others => '0');
                        s_bv   <= "0101";
                        s_q    <= to_unsigned(22, 7);
                    when 22 =>
                        -- ask for the sixteen cells round it, one every other clock
                        if s_ic(4) = '0' and s_sreq = s_sack then
                            s_sqa  <= s_fca;
                            s_sreq <= not s_sreq;
                            s_ic   <= s_ic + 1;
                            if s_ic(1 downto 0) = "11" then
                                s_scol <= s_c0;
                                if s_d2 = '1' then s_srow <= s_srow + 2; else s_srow <= s_srow + 1; end if;
                            elsif s_d2 = '1' then
                                s_scol <= s_scol + 2;
                            else
                                s_scol <= s_scol + 1;
                            end if;
                        end if;
                        -- as each arrives: the Roberts cross of it and the three before it
                        if s_sval = '1' then
                            v_v  := unsigned(s_yq2);
                            v_a  := s_sr(4);
                            v_bb := s_sr(3);
                            v_c  := s_sr(0);
                            v_e7 := signed('0' & v_a) - signed('0' & v_v);
                            if v_e7 < 0 then v_e7 := -v_e7; end if;
                            v_g1 := unsigned(v_e7(5 downto 0));
                            v_e7 := signed('0' & v_bb) - signed('0' & v_c);
                            if v_e7 < 0 then v_e7 := -v_e7; end if;
                            v_g2 := unsigned(v_e7(5 downto 0));
                            s_gr <= resize(v_g1, 7) + resize(v_g2, 7);
                            s_gk <= s_cc;
                            if s_cc(1 downto 0) /= "00" and s_cc(3 downto 2) /= "00" then
                                s_gv <= '1';
                            end if;
                            s_sr(0) <= v_v;
                            for i in 1 to 4 loop
                                s_sr(i) <= s_sr(i - 1);
                            end loop;
                            s_cc <= s_cc + 1;
                            if s_cc = 15 then
                                s_q <= to_unsigned(23, 7);
                            end if;
                        end if;
                    when 23 =>
                        s_q <= to_unsigned(24, 7);
                    when 24 =>
                        -- strength = Snap x the difference (full at 8 steps), 0 .. 32
                        if s_best >= 8 then
                            v_gq := to_unsigned(8, 4);
                        else
                            v_gq := s_best(3 downto 0);
                        end if;
                        v_st := f_mul(signed('0' & s_snap), v_gq);
                        s_st <= unsigned(v_st(7 downto 2));
                        -- from the lattice place to the winning grid corner, 32nds of a cell
                        v_kx := resize(s_c0, 9);
                        if s_d2 = '1' then
                            v_kx := v_kx + signed(resize(s_bv(1 downto 0) & '0', 9));
                            v_tx := shift_left(resize(v_kx, 14), 5) + 48;
                        else
                            v_kx := v_kx + signed(resize(s_bv(1 downto 0), 9));
                            v_tx := shift_left(resize(v_kx, 14), 5) + 32;
                        end if;
                        v_tx  := v_tx - s_x0u;
                        s_dxs <= v_tx(8 downto 0);
                        v_kx := resize(s_r0, 9);
                        if s_d2 = '1' then
                            v_kx := v_kx + signed(resize(s_bv(3 downto 2) & '0', 9));
                            v_tx := shift_left(resize(v_kx, 14), 5) + 48;
                        else
                            v_kx := v_kx + signed(resize(s_bv(3 downto 2), 9));
                            v_tx := shift_left(resize(v_kx, 14), 5) + 32;
                        end if;
                        v_tx  := v_tx - s_y0u;
                        s_dys <= v_tx(8 downto 0);
                        s_ox  <= signed(s_cmq(11 downto 6));
                        s_oy  <= signed(s_cmq(5 downto 0));
                        s_q   <= to_unsigned(25, 7);
                    when 25 =>
                        s_tph <= s_phx(15 downto 8) + s_hc;
                        s_ma <= resize(s_dxs, 14);
                        s_mb <= s_st;
                        s_q  <= to_unsigned(26, 7);
                    when 26 =>
                        s_ma <= resize(s_dys, 14);
                        s_mb <= s_st;
                        s_q  <= to_unsigned(27, 7);
                    when 27 =>
                        s_ma  <= resize(f_tri(s_tph), 14);
                        s_mb  <= s_ampc;
                        s_tph <= s_tph + 64;
                        s_q  <= to_unsigned(28, 7);
                    when 28 =>
                        v_o := resize(shift_right(s_mp, 5), 15);
                        if s_pinx = '1' then
                            s_tox <= (others => '0');
                        elsif v_o > signed(resize(s_lim, 15)) then
                            s_tox <= signed(s_lim);
                        elsif v_o < -signed(resize(s_lim, 15)) then
                            s_tox <= -signed(s_lim);
                        else
                            s_tox <= v_o(6 downto 0);
                        end if;
                        s_ma <= resize(f_tri(s_tph), 14);
                        s_mb <= s_ampc;
                        s_q  <= to_unsigned(29, 7);
                    when 29 =>
                        v_o := resize(shift_right(s_mp, 5), 15);
                        if s_pin = '1' then
                            s_toy <= (others => '0');
                        elsif v_o > signed(resize(s_lim, 15)) then
                            s_toy <= signed(s_lim);
                        elsif v_o < -signed(resize(s_lim, 15)) then
                            s_toy <= -signed(s_lim);
                        else
                            s_toy <= v_o(6 downto 0);
                        end if;
                        s_q  <= to_unsigned(30, 7);
                    when 30 =>
                        s_bx <= resize(shift_right(s_mp, 6), 6);
                        s_ox <= f_ease(s_tox(6 downto 1), s_ox);
                        s_q  <= to_unsigned(31, 7);
                    when 31 =>
                        s_by <= resize(shift_right(s_mp, 6), 6);
                        s_oy <= f_ease(s_toy(6 downto 1), s_oy);
                        s_q  <= to_unsigned(32, 7);
                    when 32 =>
                        s_cmwe <= '1';
                        v_f8 := shift_left(resize(s_ox, 8), 1) + resize(s_bx, 8);
                        if s_pinx = '1' then
                            s_fx <= (others => '0');
                        elsif v_f8 > signed(resize(s_lim, 8)) then
                            s_fx <= signed(s_lim);
                        elsif v_f8 < -signed(resize(s_lim, 8)) then
                            s_fx <= -signed(s_lim);
                        else
                            s_fx <= v_f8(6 downto 0);
                        end if;
                        v_f8 := shift_left(resize(s_oy, 8), 1) + resize(s_by, 8);
                        if s_pin = '1' then
                            s_fy <= (others => '0');
                        elsif v_f8 > signed(resize(s_lim, 8)) then
                            s_fy <= signed(s_lim);
                        elsif v_f8 < -signed(resize(s_lim, 8)) then
                            s_fy <= -signed(s_lim);
                        else
                            s_fy <= v_f8(6 downto 0);
                        end if;
                        s_q  <= to_unsigned(33, 7);
                    when 33 =>
                        s_xu <= s_x0u + resize(s_fx, 14);
                        s_yu <= s_y0u + resize(s_fy, 14);
                        s_q  <= to_unsigned(34, 7);
                    when 34 =>
                        -- the brightness under the corner; its place in pixels and lines
                        s_srow <= resize(shift_right(s_yu, 5), 8);
                        s_scol <= resize(shift_right(s_xu, 5), 8);
                        s_ma   <= s_xu;
                        s_mb   <= resize(s_cw, 6);
                        s_q    <= to_unsigned(35, 7);
                    when 35 =>
                        s_sqa  <= s_fca;
                        s_sreq <= not s_sreq;
                        s_sgot <= '0';
                        s_ma   <= s_yu;
                        s_mb   <= resize(s_ch, 6);
                        s_q    <= to_unsigned(36, 7);
                    when 36 =>
                        s_q <= to_unsigned(37, 7);
                    when 37 =>
                        s_xr <= resize(shift_right(s_mp + 16, 5), 13);
                        s_q  <= to_unsigned(38, 7);
                    when 38 =>
                        s_yr <= resize(shift_right(s_mp + 16, 5), 12);
                        s_q  <= to_unsigned(39, 7);
                    when 39 =>
                        if s_sgot = '1' then
                            -- the row's last corner is level with the one before it
                            if s_islast = '1' then
                                v_l6  := s_pl;
                                v_y12 := s_pyr;
                            else
                                v_l6  := unsigned(s_sdat);
                                v_y12 := s_yr;
                            end if;
                            s_l    <= v_l6;
                            s_yw   <= v_y12;
                            s_cta  <= s_g(0) & s_i & '0';
                            s_ctd  <= std_logic_vector(s_xr) & std_logic_vector(v_l6(5 downto 3));
                            s_ctwe <= '1';
                            s_q    <= to_unsigned(40, 7);
                        end if;
                    when 40 =>
                        s_cta  <= s_g(0) & s_i & '1';
                        s_ctd  <= std_logic_vector(s_yw) & std_logic_vector(s_l(2 downto 0)) & '0';
                        s_ctwe <= '1';
                        s_pyr  <= s_yw;
                        s_pl   <= s_l;
                        if s_i = 0 then
                            s_x0r <= s_xr;
                        end if;
                        if s_i = 1 then
                            s_q <= to_unsigned(41, 7);
                        else
                            s_q <= to_unsigned(43, 7);
                        end if;
                    when 41 =>
                        -- and the first corner is level with the second
                        s_cta  <= s_g(0) & "00000" & '0';
                        s_ctd  <= std_logic_vector(s_x0r) & std_logic_vector(s_l(5 downto 3));
                        s_ctwe <= '1';
                        s_q    <= to_unsigned(42, 7);
                    when 42 =>
                        s_cta  <= s_g(0) & "00000" & '1';
                        s_ctd  <= std_logic_vector(s_yw) & std_logic_vector(s_l(2 downto 0)) & '0';
                        s_ctwe <= '1';
                        s_q    <= to_unsigned(43, 7);
                    when 43 =>
                        if s_islast = '1' then
                            s_n <= resize(s_i, 6) + 1;
                            if s_j = 0 then
                                s_q <= to_unsigned(80, 7);
                            else
                                s_q <= to_unsigned(50, 7);
                            end if;
                        else
                            s_i   <= s_i + 1;
                            s_xbn <= s_xbn + signed(resize(s_pc, 17));
                            s_hc  <= s_hc + 37;
                            s_q   <= to_unsigned(20, 7);
                        end if;

                    -----------------------------------------------------------
                    -- the strip between this row and the one before, corner by corner in zigzag order
                    -----------------------------------------------------------
                    when 50 =>
                        s_osel <= '0';
                        s_k  <= (others => '0');
                        s_sg <= (others => '0');
                        s_q  <= to_unsigned(51, 7);
                    when 51 =>
                        v_top := s_k(0) xor s_j(0);
                        if v_top = '1' then v_h := not s_g(0); else v_h := s_g(0); end if;
                        s_ctra <= v_h & s_k(5 downto 1) & '0';
                        s_top2 <= v_top;
                        s_q    <= to_unsigned(52, 7);
                    when 52 =>
                        s_ctra(0) <= '1';
                        s_q       <= to_unsigned(53, 7);
                    when 53 =>
                        s_wnx <= signed(s_ctq(15 downto 3));
                        s_wnl <= s_ctq(2 downto 0);
                        s_q   <= to_unsigned(54, 7);
                    when 54 =>
                        s_wx0 <= s_wx1; s_wy0 <= s_wy1; s_wl0 <= s_wl1;
                        s_wx1 <= s_wx2; s_wy1 <= s_wy2; s_wl1 <= s_wl2;
                        s_wx2 <= s_wnx;
                        s_wy2 <= signed(s_ctq(15 downto 4));
                        s_wl2 <= unsigned(s_wnl) & unsigned(s_ctq(3 downto 1));
                        s_q   <= to_unsigned(84, 7);
                    when 84 =>
                        -- (the corners' differences settle)
                        s_q   <= to_unsigned(55, 7);
                    when 55 =>
                        if s_k = 0 then
                            s_q <= to_unsigned(77, 7);
                        else
                            -- the edge between the two newest corners, from its upper end
                            if s_top2 = '1' then
                                s_ext <= s_wx2; s_eyt <= s_wy2; s_eyb <= s_wy1;
                            else
                                s_ext <= s_wx1; s_eyt <= s_wy1; s_eyb <= s_wy2;
                            end if;
                            s_dneg <= v_pp(13) xor s_top2;
                            s_dnum <= v_p9 & x"00";
                            if v_aq = 0 then
                                v_d8 := to_unsigned(1, 8);
                            elsif v_aq > 255 then
                                v_d8 := to_unsigned(255, 8);
                            else
                                v_d8 := v_aq(7 downto 0);
                            end if;
                            s_dy   <= v_d8;
                            s_dden <= '0' & v_d8;
                            s_dgo  <= '1';
                            -- the face of the three newest: its middle, to a store column
                            v_gx := resize(s_wx0, 15) + shift_left(resize(s_wx1, 15), 1) + resize(s_wx2, 15);
                            if v_gx < 0 then
                                s_ma <= (others => '0');
                            else
                                s_ma <= resize(shift_right(v_gx, 2), 14);
                            end if;
                            s_mb <= s_invx;
                            s_q  <= to_unsigned(56, 7);
                        end if;
                    when 56 =>
                        v_gy := resize(s_wy0, 14) + shift_left(resize(s_wy1, 14), 1) + resize(s_wy2, 14);
                        if v_gy < 0 then
                            s_ma <= (others => '0');
                        else
                            s_ma <= resize(shift_right(v_gy, 2), 14);
                        end if;
                        s_mb <= s_invy;
                        -- the fold: the brightness across the face, toward the lamp
                        if s_top2 = s_lamp then
                            v_la := s_wl2;
                        else
                            v_la := s_wl0;
                        end if;
                        v_dl := signed(resize(v_la, 7)) - signed(resize(s_wl1, 7));
                        if v_dl > 11 then
                            v_d5 := to_signed(11, 5);
                        elsif v_dl < -11 then
                            v_d5 := to_signed(-11, 5);
                        else
                            v_d5 := v_dl(4 downto 0);
                        end if;
                        if s_top2 = '1' then
                            s_dl <= v_d5;
                        else
                            s_dl <= -v_d5;
                        end if;
                        s_q  <= to_unsigned(57, 7);
                    when 57 =>
                        s_ma <= resize(s_dl, 14);
                        s_mb <= s_fold;
                        s_q  <= to_unsigned(58, 7);
                    when 58 =>
                        case s_nx is
                            when "01"   => v_cq := '0' & unsigned(s_mp(19 downto 9));
                            when "10"   => v_cq := "00" & unsigned(s_mp(19 downto 10));
                            when others => v_cq := unsigned(s_mp(19 downto 8));
                        end case;
                        if v_cq > 79 then
                            s_scol <= to_signed(79, 8);
                        else
                            s_scol <= signed(resize(v_cq(6 downto 0), 8));
                        end if;
                        s_q <= to_unsigned(59, 7);
                    when 59 =>
                        case s_ny is
                            when "01"   => v_cq := '0' & unsigned(s_mp(19 downto 9));
                            when "10"   => v_cq := "00" & unsigned(s_mp(19 downto 10));
                            when others => v_cq := unsigned(s_mp(19 downto 8));
                        end case;
                        if v_cq > resize(s_rmax, 12) then
                            s_srow <= signed(resize(s_rmax, 8));
                        else
                            s_srow <= signed(resize(v_cq(5 downto 0), 8));
                        end if;
                        s_q <= to_unsigned(60, 7);
                    when 60 =>
                        s_lit  <= to_signed(256, 10) + resize(shift_right(s_mp, 3), 10);
                        s_sqa  <= s_fca;
                        s_sqc  <= resize(unsigned(s_srow(5 downto 1)) & "00000", 10) + resize(unsigned(s_srow(5 downto 1)) & "000", 10)
                                  + resize(unsigned(s_scol(6 downto 1)), 10);
                        s_sreq <= not s_sreq;
                        s_sgot <= '0';
                        s_q    <= to_unsigned(61, 7);
                    when 61 =>
                        -- the camera's strength: brightness about the middle, colour about none
                        if s_sgot = '1' then
                            s_ma <= resize(signed('0' & s_sdat) - 32, 14);
                            s_mb <= s_gain;
                            s_q  <= to_unsigned(62, 7);
                        end if;
                    when 62 =>
                        s_ma <= resize(signed(s_cdat(11 downto 6)), 14);
                        s_mb <= s_cg;
                        s_q  <= to_unsigned(63, 7);
                    when 63 =>
                        s_ma <= resize(signed(s_cdat(5 downto 0)), 14);
                        s_mb <= s_cg;
                        s_q  <= to_unsigned(81, 7);
                    when 81 =>
                        v_g12 := s_mp(11 downto 0) + 16;
                        s_ma  <= resize(s_lit, 14);
                        s_mb  <= unsigned((not v_g12(10)) & v_g12(9 downto 5));
                        s_q   <= to_unsigned(82, 7);
                    when 82 =>
                        v_g12 := s_mp(11 downto 0) + 16;
                        s_fu  <= v_g12(11 downto 5);
                        s_q   <= to_unsigned(83, 7);
                    when 83 =>
                        v_g12 := s_mp(11 downto 0) + 16;
                        s_fv  <= v_g12(11 downto 5);
                        s_q   <= to_unsigned(64, 7);
                    when 64 =>
                        -- the lit brightness, 0 .. 255, then the palette: a floor and full or half range for
                        -- the brightness, a tint for the colour (its strength was in the gain)
                        v_y8 := resize(shift_right(s_mp, 6), 14);
                        if v_y8 < 0 then
                            v_yy := (others => '0');
                        elsif v_y8 > 255 then
                            v_yy := (others => '1');
                        else
                            v_yy := unsigned(v_y8(7 downto 0));
                        end if;
                        case to_integer(s_pal) is
                            when 2 =>       -- white card
                                v_yof := to_unsigned(128, 9); v_hf := '1'; v_uo := to_signed(-1, 8); v_vo := to_signed(1, 8);
                            when 3 =>       -- kraft
                                v_yof := to_unsigned(56, 9);  v_hf := '1'; v_uo := to_signed(-5, 8); v_vo := to_signed(4, 8);
                            when 4 =>       -- pastel
                                v_yof := to_unsigned(120, 9); v_hf := '1'; v_uo := to_signed(0, 8);  v_vo := to_signed(0, 8);
                            when 7 =>       -- blueprint
                                v_yof := to_unsigned(64, 9);  v_hf := '1'; v_uo := to_signed(10, 8); v_vo := to_signed(-5, 8);
                            when others =>  -- natural, vivid, neon, mono
                                v_yof := to_unsigned(0, 9);   v_hf := '0'; v_uo := to_signed(0, 8);  v_vo := to_signed(0, 8);
                        end case;
                        if v_hf = '1' then
                            v_yo := v_yof + resize(v_yy(7 downto 1), 9);
                        else
                            v_yo := resize(v_yy, 9);
                        end if;
                        v_cu := resize(s_fu, 8) + v_uo;
                        v_cv := resize(s_fv, 8) + v_vo;
                        if v_yo(8) = '1' then
                            s_fcd(15 downto 10) <= (others => '1');
                        else
                            s_fcd(15 downto 10) <= std_logic_vector(v_yo(7 downto 2));
                        end if;
                        if v_cu > 15 then
                            s_fcd(9 downto 5) <= "01111";
                        elsif v_cu < -16 then
                            s_fcd(9 downto 5) <= "10000";
                        else
                            s_fcd(9 downto 5) <= std_logic_vector(v_cu(4 downto 0));
                        end if;
                        if v_cv > 15 then
                            s_fcd(4 downto 0) <= "01111";
                        elsif v_cv < -16 then
                            s_fcd(4 downto 0) <= "10000";
                        else
                            s_fcd(4 downto 0) <= std_logic_vector(v_cv(4 downto 0));
                        end if;
                        s_q <= to_unsigned(65, 7);
                    when 65 =>
                        if s_k >= 2 then
                            s_fcwe <= '1';
                        end if;
                        s_q <= to_unsigned(66, 7);
                    when 66 =>
                        -- the edge's slope, pixels a line, 4.8
                        if s_dgo = '0' and s_dbusy = '0' then
                            v_q := s_dvq;
                            if v_q > 2047 then
                                v_q := to_unsigned(2047, 17);
                            end if;
                            if s_dneg = '1' then
                                s_m <= -signed(resize(v_q(10 downto 0), 12));
                            else
                                s_m <= signed(resize(v_q(10 downto 0), 12));
                            end if;
                            -- its lines above the top of the picture
                            v_n := -resize(s_eyt, 13);
                            if s_eyt >= 0 then
                                s_nn <= (others => '0');
                            elsif v_n > signed(resize(s_dy, 13)) then
                                s_nn <= s_dy;
                            else
                                s_nn <= unsigned(v_n(7 downto 0));
                            end if;
                            s_q <= to_unsigned(67, 7);
                        end if;
                    when 67 =>
                        -- x + 256 at the line before its first (half a step back from the upper corner)
                        v_x20 := shift_left(resize(s_ext + 256, 20), 8) - resize(shift_right(s_m, 1), 20);
                        s_xi  <= unsigned(v_x20);
                        v_r13 := resize(s_eyt, 13) - resize(s_bprev, 13);
                        if v_r13 < 0 then
                            s_ytr <= (others => '0');
                        elsif v_r13 > 255 then
                            s_ytr <= (others => '1');
                        else
                            s_ytr <= unsigned(v_r13(7 downto 0));
                        end if;
                        v_r13 := resize(s_eyb, 13) - resize(s_bprev, 13);
                        if v_r13 < 0 then
                            s_ybr <= (others => '0');
                        elsif v_r13 > 255 then
                            s_ybr <= (others => '1');
                        else
                            s_ybr <= unsigned(v_r13(7 downto 0));
                        end if;
                        if s_nn /= 0 then
                            s_q  <= to_unsigned(68, 7);
                        else
                            s_q  <= to_unsigned(72, 7);
                        end if;
                    when 68 =>
                        s_xi <= s_xi + unsigned(resize(s_m, 20));
                        s_nn <= s_nn - 1;
                        if s_nn = 1 then
                            s_q <= to_unsigned(72, 7);
                        end if;
                    when 72 =>
                        s_eywe <= '1';
                        s_xqa  <= s_g(1 downto 0) & (s_k - 1);
                        s_xreq <= not s_xreq;
                        s_osel <= '1';
                        s_q    <= to_unsigned(73, 7);
                    when 73 =>
                        if s_xreq = s_xack then
                            s_q <= to_unsigned(74, 7);
                        end if;
                    when 74 =>
                        -- the lower row's outline: the segment between its two newest corners
                        if s_k >= 2 and s_top2 = '0' and s_wx2 > 0 then
                            if v_ap = 0 then
                                s_dden <= to_unsigned(1, 9);
                            else
                                s_dden <= v_p9;
                            end if;
                            s_dneg <= v_qq(12);
                            s_dnum <= v_q9 & x"00";
                            s_dgo  <= '1';
                            s_q    <= to_unsigned(75, 7);
                        else
                            s_q    <= to_unsigned(77, 7);
                        end if;
                    when 75 =>
                        s_q <= to_unsigned(76, 7);
                    when 76 =>
                        if s_dgo = '0' and s_dbusy = '0' then
                            v_q := s_dvq;
                            if v_q > 511 then
                                v_q := to_unsigned(511, 17);
                            end if;
                            if s_dneg = '1' then
                                v_sl := -signed(resize(v_q(8 downto 0), 10));
                            else
                                v_sl := signed(resize(v_q(8 downto 0), 10));
                            end if;
                            if s_wx2 > 2047 then
                                v_xe := to_unsigned(2047, 11);
                            else
                                v_xe := unsigned(s_wx2(10 downto 0));
                            end if;
                            v_ys := resize(s_wy0, 13) + 256;
                            if v_ys < 0 then
                                v_ys := (others => '0');
                            elsif v_ys > 2047 then
                                v_ys := to_signed(2047, 13);
                            end if;
                            s_olwd <= std_logic_vector(v_xe) & std_logic_vector(v_ys(10 downto 0)) & std_logic_vector(v_sl);
                            s_olwa <= '0' & s_g(1 downto 0) & s_sg;
                            s_olwe <= '1';
                            s_sg   <= s_sg + 1;
                            s_q    <= to_unsigned(77, 7);
                        end if;
                    when 77 =>
                        s_osel <= '0';
                        if s_k = (s_n(4 downto 0) & '0') - 1 then
                            s_q <= to_unsigned(80, 7);
                        else
                            s_k <= s_k + 1;
                            s_q <= to_unsigned(51, 7);
                        end if;

                    -----------------------------------------------------------
                    -- the row is ready; the next, or the next field's first
                    -----------------------------------------------------------
                    when 80 =>
                        s_gd    <= s_g;
                        s_bprev <= s_bcur;
                        if s_lastrow = '1' then
                            s_q <= to_unsigned(0, 7);
                        else
                            s_j    <= s_j + 1;
                            s_yb   <= s_yb + signed(resize(s_rc, 17));
                            s_hrow <= s_hrow + 101;
                            s_g    <= s_g + 1;
                            s_q    <= to_unsigned(10, 7);
                        end if;
                    when others =>
                        s_q <= to_unsigned(0, 7);
                end case;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The edge memory's write: the line pass first, then the sequencer
    ---------------------------------------------------------------------------
    p_xw : process(clk)
    begin
        if rising_edge(clk) then
            s_xmwe <= '0';
            if s_lw = '1' then
                s_xmwe <= '1';
                s_xmwa <= s_lwa;
                s_xmwd <= s_lwd;
            elsif s_xreq /= s_xack then
                s_xmwe <= '1';
                s_xmwa <= s_xqa;
                s_xmwd <= std_logic_vector(s_xi) & std_logic_vector(s_m);
                s_xack <= s_xreq;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Lines. In vertical blanking the next field's mesh takes over. Then, a
    -- line ahead of the scan, a pass steps every edge of the two strips the
    -- line can be in and writes each strip's list (an edge every other clock)
    ---------------------------------------------------------------------------
    p_lp : process(clk)
        variable v_ls  : std_logic;
        variable v_d4  : signed(3 downto 0);
        variable v_b   : signed(11 downto 0);
        variable v_min : unsigned(2 downto 0);
        variable v_l13 : signed(12 downto 0);
        variable v_x   : unsigned(19 downto 0);
        variable v_m   : signed(11 downto 0);
        variable v_lc  : unsigned(7 downto 0);
        variable v_cr  : boolean;
        variable v_am  : unsigned(10 downto 0);
        variable v_aq  : unsigned(4 downto 0);
        variable v_w7  : unsigned(6 downto 0);
        variable v_n8  : unsigned(7 downto 0);
        variable v_xr  : unsigned(19 downto 0);
        variable v_x12 : unsigned(11 downto 0);
        variable v_p   : unsigned(11 downto 0);
        variable v_len : unsigned(7 downto 0);
        variable v_fc  : unsigned(5 downto 0);
        variable v_un  : std_logic;
        variable v_sl  : unsigned(1 downto 0);
    begin
        if rising_edge(clk) then
            v_ls    := g_avid and not s_av(1);
            s_pdone <= '0';
            s_jmp   <= '0';
            s_lw    <= '0';
            s_liwe  <= '0';
            s_kmx   <= (s_nd(4 downto 0) & '0') - 2;
            s_bq    <= s_bst(to_integer(s_bsel));

            if v_ls = '1' then
                s_ycur <= s_ycur + 1;
            end if;

            if s_fld = '1' then
                s_jp <= '1';
            end if;
            if s_jp = '1' and s_fld = '0' and s_nft /= s_nfa and s_lb = '0' then
                s_dd    <= s_g0 + 1;
                s_dgen  <= s_gen;
                s_nfa   <= s_nft;
                s_jp    <= '0';
                s_yp    <= to_signed(-1, 12);
                s_ycur  <= to_signed(-1, 12);
                s_first <= '1';
                s_run   <= '1';
                s_jmp   <= '1';
                -- the joins: half a gap, or half a crease or wire where that is wider
                if s_sw(3) = '1' then
                    v_min := s_wmin;
                elsif s_sw(0) = '1' then
                    v_min := s_cmin;
                else
                    v_min := (others => '0');
                end if;
                if s_tqn > resize(v_min, 7) then
                    s_tq <= s_tqn;
                    if s_ilc = '1' then s_tlq <= '0' & s_tqn(6 downto 1); else s_tlq <= s_tqn; end if;
                else
                    s_tq <= resize(v_min, 7);
                    if s_ilc = '1' then s_tlq <= resize(v_min(2 downto 1), 7); else s_tlq <= resize(v_min, 7); end if;
                end if;
                if s_tqn > resize(s_cmin, 7) then s_gapm <= '1'; else s_gapm <= '0'; end if;
            end if;

            -- the pass's tags move a stage a clock
            s_tv   <= '0' & s_tv(0 to 4);
            s_ts   <= '0' & s_ts(0 to 4);
            s_tend <= '0' & s_tend(0 to 4);
            for i in 1 to 5 loop
                s_te(i) <= s_te(i - 1);
            end loop;

            case to_integer(s_ls) is
                when 0 =>
                    v_d4 := signed(s_gd - s_dd);
                    if s_run = '1' and s_jp = '0' and s_fld = '0' and s_yp /= s_ycur + 1 and v_d4 >= 1 then
                        s_yn <= s_yp + 1;
                        s_lb <= '1';
                        if s_first = '1' then
                            s_bsel <= s_dd(1 downto 0) - 1;
                        else
                            s_bsel <= s_dd(1 downto 0) + 1;
                        end if;
                        s_ls <= to_unsigned(1, 3);
                    end if;
                when 1 =>
                    s_bsel <= s_dd(1 downto 0);
                    s_ls   <= to_unsigned(5, 3);
                when 5 =>
                    -- has the line reached the next row of corners? (the field's first line takes both starts)
                    v_d4 := signed(s_gd - s_dd);
                    if s_first = '1' then
                        s_bsu <= s_bq;
                        s_ls  <= to_unsigned(6, 3);
                    else
                        if v_d4 >= 2 and s_bgen(to_integer(s_dd(1 downto 0) + 1)) = s_dgen and s_yn >= s_bq then
                            s_dd  <= s_dd + 1;
                            s_bsu <= s_bsl;
                            s_bsl <= s_bq;
                        end if;
                        s_ls <= to_unsigned(2, 3);
                    end if;
                when 6 =>
                    s_bsl   <= s_bq;
                    s_nd    <= s_n;
                    s_first <= '0';
                    s_ls    <= to_unsigned(2, 3);
                when 2 =>
                    -- the line, counted from each strip's start
                    v_l13 := resize(s_yn, 13) - resize(s_bsu, 13);
                    if v_l13 < 0 then s_lu <= (others => '0'); elsif v_l13 > 255 then s_lu <= (others => '1'); else s_lu <= unsigned(v_l13(7 downto 0)); end if;
                    v_l13 := resize(s_yn, 13) - resize(s_bsl, 13);
                    if v_l13 < 0 then s_ll <= (others => '0'); elsif v_l13 > 255 then s_ll <= (others => '1'); else s_ll <= unsigned(v_l13(7 downto 0)); end if;
                    s_le   <= (others => '0');
                    s_lstr <= '0';
                    s_lph  <= '0';
                    s_ls   <= to_unsigned(3, 3);
                when 3 =>
                    s_lph <= not s_lph;
                    if s_lph = '0' then
                        if s_lstr = '1' then
                            s_xra <= (s_dd(1 downto 0) + 1) & s_le;
                        else
                            s_xra <= s_dd(1 downto 0) & s_le;
                        end if;
                        s_tv(0) <= '1';
                        s_ts(0) <= s_lstr;
                        s_te(0) <= s_le;
                        if s_le = s_kmx then
                            s_tend(0) <= '1';
                            s_le      <= (others => '0');
                            if s_lstr = '1' then
                                s_lwt <= (others => '0');
                                s_ls  <= to_unsigned(4, 3);
                            else
                                s_lstr <= '1';
                            end if;
                        else
                            s_le <= s_le + 1;
                        end if;
                    end if;
                when 4 =>
                    s_lwt <= s_lwt + 1;
                    if s_lwt = 9 then
                        s_yp    <= s_yn;
                        s_dn    <= s_dd;
                        s_lb    <= '0';
                        s_pdone <= '1';
                        s_ls    <= to_unsigned(0, 3);
                    end if;
                when others =>
                    s_ls <= to_unsigned(0, 3);
            end case;

            -- stage 2: the edge out of memory, re-registered
            s_xm2 <= s_xmq;
            s_ey2 <= s_eyq;

            -- stage 3: step it if the line crosses it; how far its slope slants
            v_x := unsigned(s_xm2(31 downto 12));
            v_m := signed(s_xm2(11 downto 0));
            if s_ts(2) = '1' then v_lc := s_ll; else v_lc := s_lu; end if;
            v_cr := v_lc >= unsigned(s_ey2(15 downto 8)) and v_lc < unsigned(s_ey2(7 downto 0));
            if v_cr then
                v_x := v_x + unsigned(resize(v_m, 20));
            end if;
            s_c3x <= v_x;
            if v_cr then s_c3f <= '0'; else s_c3f <= '1'; end if;
            if s_tv(2) = '1' and v_cr then
                s_lw <= '1';
            end if;
            if s_ts(2) = '1' then
                s_lwa <= (s_dd(1 downto 0) + 1) & s_te(2);
            else
                s_lwa <= s_dd(1 downto 0) & s_te(2);
            end if;
            s_lwd <= std_logic_vector(v_x) & s_xm2(11 downto 0);
            if v_m < 0 then
                v_m := -v_m;
            end if;
            v_am := unsigned(v_m(10 downto 0));
            if s_ilc = '1' then
                v_aq := '0' & v_am(10 downto 7);
            else
                v_aq := v_am(10 downto 6);
            end if;
            if v_aq < 3 then
                s_c3k <= "00";
            elsif v_aq < 6 then
                s_c3k <= "01";
            elsif v_aq < 10 then
                s_c3k <= "10";
            else
                s_c3k <= "11";
            end if;

            -- stage 4: the first pixel right of it; the join's width, wider on a slanting edge
            v_xr  := s_c3x + 128;
            v_x12 := v_xr(19 downto 8);
            if v_x12 < 256 then
                s_c4x <= (others => '0');
            elsif v_x12 >= 2303 then
                s_c4x <= to_unsigned(2047, 11);
            else
                v_x12 := v_x12 - 256;
                s_c4x <= v_x12(10 downto 0);
            end if;
            v_w7 := '0' & s_tq(6 downto 1);
            case s_c3k is
                when "00"   => v_n8 := '0' & v_w7;
                when "01"   => v_n8 := ('0' & v_w7) + ("00" & v_w7(6 downto 1));
                when "10"   => v_n8 := v_w7 & '0';
                when others => v_n8 := (v_w7 & '0') + ('0' & v_w7);
            end case;
            if s_c3f = '1' then
                s_c4n <= (others => '0');
            elsif v_n8(7) = '1' then
                s_c4n <= (others => '1');
            else
                s_c4n <= v_n8(6 downto 0);
            end if;

            -- stage 5: into the list when it is right of every edge before it
            v_len := '0' & s_c4n;
            if s_te(4) = 0 then
                v_fc := (others => '0');
            else
                v_fc := s_te(4) - 1;
            end if;
            if s_ts(4) = '1' then v_un := not s_dd(0); else v_un := s_dd(0); end if;
            if s_tv(4) = '1' and s_c4x > s_llast then
                s_liwe  <= '1';
                s_liwa  <= s_yn(0) & v_un & s_lidx;
                s_liwd  <= "0000000" & std_logic_vector(s_c4x) & std_logic_vector(v_fc) & std_logic_vector(v_len);
                s_lidx  <= s_lidx + 1;
                s_llast <= s_c4x;
            end if;

            -- stage 6, after a strip's last edge: an entry that is never reached
            if s_ts(5) = '1' then v_un := not s_dd(0); else v_un := s_dd(0); end if;
            if s_tv(5) = '1' and s_tend(5) = '1' then
                s_liwe  <= '1';
                s_liwa  <= s_yn(0) & v_un & s_lidx;
                s_liwd  <= "0000000" & std_logic_vector(to_unsigned(2047, 11)) & std_logic_vector(s_kmx - 1) & x"00";
                s_lidx  <= (others => '0');
                s_llast <= (others => '0');
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Pixels (the pixel at t16). Two walkers, upper and lower strip: each
    -- holds the next entry of its list and the one after; past an entry the
    -- face is the next entry's. Two outlines, the rows of corners above and
    -- below: a running height above the line, a segment at a time. All four
    -- are loaded in the blanking before the line
    ---------------------------------------------------------------------------
    p_eng : process(clk)
        type t_b2 is array (0 to 1) of boolean;
        variable v_act : std_logic;
        variable v_rst : boolean;
        variable v_p, v_q, v_g, v_o : t_b2;
        variable v_ei  : signed(11 downto 0);
        variable v_h6  : unsigned(5 downto 0);
        variable v_b20 : signed(19 downto 0);
        variable v_sl  : signed(9 downto 0);
    begin
        if rising_edge(clk) then
            v_act := s_av(12);
            v_rst := (s_av(12) = '0' and s_av(13) = '1') or (s_pdone = '1' and s_av(12) = '0');

            if v_act = '1' then
                s_px <= s_px + 1;
            end if;

            -- the walkers
            for w in 0 to 1 loop
                v_p(w) := v_act = '1' and w_rv(w) = '1' and w_r2v(w) = '1' and s_px >= w_xi(w);
                v_q(w) := (w_rv(w) = '0' or w_r2v(w) = '0' or v_p(w)) and w_t0(w) = '0' and w_t1(w) = '0';
            end loop;
            w_t1 <= w_t0;
            w_t0 <= "00";
            if v_q(0) then
                s_lia    <= s_bank & s_dc(0) & w_ptr(0);
                w_ptr(0) <= w_ptr(0) + 1;
                w_t0(0)  <= '1';
            elsif v_q(1) then
                s_lia    <= s_bank & (not s_dc(0)) & w_ptr(1);
                w_ptr(1) <= w_ptr(1) + 1;
                w_t0(1)  <= '1';
            end if;
            for w in 0 to 1 loop
                if w_t1(w) = '1' then
                    w_x2(w)  <= unsigned(s_liq(24 downto 14));
                    w_f2(w)  <= unsigned(s_liq(13 downto 8));
                    w_l2(w)  <= unsigned(s_liq(7 downto 0));
                    w_r2v(w) <= '1';
                end if;
                if (w_rv(w) = '0' and w_r2v(w) = '1') or v_p(w) then
                    w_xi(w)  <= w_x2(w);
                    w_f(w)   <= w_f2(w);
                    w_l(w)   <= w_l2(w);
                    w_rv(w)  <= '1';
                    w_r2v(w) <= '0';
                end if;
                -- past an edge: the next face, and the join runs from here for the edge's width. Its first
                -- half lies against the face just left (kept in w_fp), its second against the new one
                if v_p(w) then
                    w_fo(w) <= w_f2(w);
                    w_fp(w) <= w_f(w);
                    w_hh(w) <= resize(w_l(w)(6 downto 1), 7) + resize(w_l(w)(0 downto 0), 7);
                    if w_l(w)(6 downto 0) /= 0 then
                        w_za(w) <= '1';
                        w_gc(w) <= w_l(w)(6 downto 0) - 1;
                    else
                        w_za(w) <= '0';
                        w_gc(w) <= (others => '0');
                    end if;
                    if w_l(w)(6 downto 1) /= 0 then
                        w_zn(w) <= '1';
                    else
                        w_zn(w) <= '0';
                    end if;
                else
                    w_fo(w) <= w_f(w);
                    if w_gc(w) /= 0 then
                        w_za(w) <= '1';
                        if v_act = '1' then
                            w_gc(w) <= w_gc(w) - 1;
                        end if;
                        if w_gc(w) > w_hh(w) then
                            w_zn(w) <= '1';
                        else
                            w_zn(w) <= '0';
                        end if;
                    else
                        w_za(w) <= '0';
                        w_zn(w) <= '0';
                    end if;
                end if;
            end loop;

            -- the outline: the row of corners between the two strips
            v_g(0) := d_nv(0) = '1' and (d_cv(0) = '0' or (v_act = '1' and s_px >= d_xe(0)));
            v_o(0) := (d_nv(0) = '0' or v_g(0)) and d_t(0) = "0000";
            d_t(0) <= d_t(0)(2 downto 0) & '0';
            if v_o(0) then
                s_ola    <= '0' & s_dc(1 downto 0) & d_ptr(0);
                d_ptr(0) <= d_ptr(0) + 1;
                d_t(0)(0) <= '1';
            end if;
            if d_t(0)(1) = '1' then
                d_raw(0) <= s_olq;
            end if;
            if d_t(0)(2) = '1' then
                d_pe(0) <= signed(resize(unsigned(d_raw(0)(20 downto 10)), 12)) + s_ylm;
            end if;
            if d_t(0)(3) = '1' then
                v_sl  := signed(d_raw(0)(9 downto 0));
                v_b20 := d_pe(0) & "10000000";
                d_nb(0)  <= v_b20 + resize(v_sl, 20);
                d_ns(0)  <= v_sl;
                d_nxe(0) <= unsigned(d_raw(0)(31 downto 21));
                d_nv(0)  <= '1';
            end if;
            if v_g(0) then
                d_e(0)   <= d_nb(0);
                d_s(0)   <= d_ns(0);
                d_xe(0)  <= d_nxe(0);
                d_cv(0)  <= '1';
                d_nv(0)  <= '0';
            elsif v_act = '1' then
                d_e(0) <= d_e(0) + resize(d_s(0), 20);
            end if;
            -- below it is the lower strip. The join lies across it: half its height above, half below
            v_ei := d_e(0)(19 downto 8);
            v_h6 := s_tlq(6 downto 1);
            d_bel(0) <= d_e(0)(19);
            if v_ei(11 downto 6) = "000000" and unsigned(v_ei(5 downto 0)) < resize(v_h6(5 downto 1), 6) + resize(v_h6(0 downto 0), 6) then
                d_az(0) <= '1';
            else
                d_az(0) <= '0';
            end if;
            if v_ei(11 downto 6) = "111111" and unsigned(not v_ei(5 downto 0)) < resize(v_h6(5 downto 1), 6) then
                d_bz(0) <= '1';
            else
                d_bz(0) <= '0';
            end if;

            if s_jmp = '1' then
                s_lv <= '0';
            end if;
            if v_rst then
                -- the line to come
                s_px   <= (others => '0');
                s_dc   <= s_dn;
                s_ylm  <= to_signed(-258, 12) - s_ycur;
                s_bank <= not s_ycur(0);
                if s_run = '1' and s_yp = s_ycur + 1 then s_lv <= '1'; else s_lv <= '0'; end if;
                w_rv   <= "00";
                w_r2v  <= "00";
                w_t0   <= "00";
                w_t1   <= "00";
                w_ptr  <= (others => (others => '0'));
                w_gc   <= (others => (others => '0'));
                d_cv   <= "00";
                d_nv   <= "00";
                d_t    <= (others => (others => '0'));
                d_ptr  <= (others => (others => '0'));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Draw: which strip, which face, which side of a join; the face's colour;
    -- [1 2 1] and the blanking gate
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_bel, v_za, v_zn, v_va, v_vb, v_gr, v_sh : std_logic;
        variable v_f, v_fp : unsigned(5 downto 0);
        variable v_sl  : unsigned(1 downto 0);
        variable v_y6  : unsigned(5 downto 0);
        variable v_u5, v_v5 : signed(4 downto 0);
        variable v_y   : unsigned(9 downto 0);
        variable v_c   : signed(10 downto 0);
        variable v_fl  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- t18: below the outline = the lower strip. A join is the run right of an edge, or the lines across
            -- the outline. With Apart half of it is a face's side in shade (the side away from the lamp, and
            -- the upper face's lower side), the other half the ground
            v_bel := d_bel(0);
            if v_bel = '1' then
                v_f := w_fo(1); v_fp := w_fp(1); v_za := w_za(1); v_zn := w_zn(1); v_sl := s_dc(1 downto 0) + 1;
            else
                v_f := w_fo(0); v_fp := w_fp(0); v_za := w_za(0); v_zn := w_zn(0); v_sl := s_dc(1 downto 0);
            end if;
            v_va := d_az(0) and not v_bel;
            v_vb := d_bz(0) and v_bel;
            -- the ground's half of a join: away from the face in shade, and below the outline
            v_gr := (v_za and not (v_zn xor s_sw(2))) or v_vb;
            v_sh := (v_za or v_va) and not v_gr;
            if v_za = '1' and v_zn = '1' and s_sw(2) = '0' then
                s_fra <= v_sl & v_fp;
            else
                s_fra <= v_sl & v_f;
            end if;
            if s_lv = '0' then
                s_cz <= "10";
            elsif s_sw(3) = '1' then
                -- Wire: the joins alone, in the face's colour
                if v_za = '1' or v_va = '1' or v_vb = '1' then
                    s_cz <= '0' & (v_sh and s_sw(0));
                else
                    s_cz <= "10";
                end if;
            elsif v_za = '0' and v_va = '0' and v_vb = '0' then
                s_cz <= "00";
            elsif s_gapm = '0' then
                s_cz <= '0' & s_sw(0);
            elsif s_sw(0) = '1' and v_sh = '1' then
                s_cz <= "01";
            else
                s_cz <= "10";
            end if;

            -- t19, t20: the face's colour out of memory
            s_fc2 <= s_fcq;
            s_cz1 <= s_cz;
            s_cz2 <= s_cz1;

            -- t21: to 10 bits. A crease is the face at 5/8; the ground is black or white
            v_y6 := unsigned(s_fc2(15 downto 10));
            v_u5 := signed(s_fc2(9 downto 5));
            v_v5 := signed(s_fc2(4 downto 0));
            if s_cz2 = "01" then
                v_y6 := resize(v_y6(5 downto 1), 6) + resize(v_y6(5 downto 3), 6);
            end if;
            v_y := to_unsigned(64, 10) + resize(v_y6 & "000", 10) + resize(v_y6 & "00", 10);
            if s_av(16) = '0' then
                null;
            elsif s_cz2(1) = '1' then
                if s_sw(1) = '1' then
                    s21_y <= to_unsigned(820, 10);
                else
                    s21_y <= to_unsigned(64, 10);
                end if;
                s21_u <= to_unsigned(512, 10);
                s21_v <= to_unsigned(512, 10);
            else
                s21_y <= v_y;
                v_c   := to_signed(512, 11) + shift_left(resize(v_u5, 11), 5) - shift_left(resize(v_u5, 11), 2);
                s21_u <= unsigned(v_c(9 downto 0));
                v_c   := to_signed(512, 11) + shift_left(resize(v_v5, 11), 5) - shift_left(resize(v_v5, 11), 2);
                s21_v <= unsigned(v_c(9 downto 0));
            end if;

            -- t23: [1 2 1] / 4 on Y, U and V (t21 holds through blanking: the line's last pixel repeats)
            s22_y <= s21_y; s22_u <= s21_u; s22_v <= s21_v;
            s23_py <= s22_y; s23_pu <= s22_u; s23_pv <= s22_v;
            v_fl := resize(s21_y, 12) + resize(s22_y & '0', 12) + resize(s23_py, 12) + 2;
            s23_y <= v_fl(11 downto 2);
            v_fl := resize(s21_u, 12) + resize(s22_u & '0', 12) + resize(s23_pu, 12) + 2;
            s23_u <= v_fl(11 downto 2);
            v_fl := resize(s21_v, 12) + resize(s22_v & '0', 12) + resize(s23_pv, 12) + 2;
            s23_v <= v_fl(11 downto 2);

            -- t24: gate (U and V exchanged for the hardware)
            if s_av(19) = '1' then
                s_out.y <= std_logic_vector(s23_y);
                s_out.u <= std_logic_vector(s23_v);
                s_out.v <= std_logic_vector(s23_u);
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= s_av(19);
            s_out.field_n <= s_sy(23)(2);
            s_out.vsync_n <= s_sy(23)(1);
            s_out.hsync_n <= s_sy(23)(0);
        end if;
    end process;

    data_out <= s_out;

    ---------------------------------------------------------------------------
    -- Controls: once a field, in vertical blanking
    ---------------------------------------------------------------------------
    p_ctl : process(clk)
        variable v_k : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            if s_fld = '1' then
                -- the slider holds inside +-3 counts (it follows freely for the first 15 fields); the knobs
                -- are taken as they are, a field at a time
                v_k := unsigned(registers_in(0));
                s_h1 <= v_k;
                v_k := unsigned(registers_in(1));
                s_h2 <= v_k;
                v_k := unsigned(registers_in(2));
                s_h3 <= v_k;
                v_k := unsigned(registers_in(3));
                s_h4 <= v_k;
                v_k := unsigned(registers_in(4));
                s_h5 <= v_k;
                v_k := unsigned(registers_in(5));
                s_h6 <= v_k;
                v_k := unsigned(registers_in(7));
                if s_nf /= 15 or f_move(v_k, s_h12) then s_h12 <= v_k; end if;
                if s_nf /= 15 then s_nf <= s_nf + 1; end if;
                s_sw   <= registers_in(6)(4 downto 0);
                s_fcq2 <= s_fcq2 + resize(s_fstep, 12);
                s_gain <= resize(s_h6(9 downto 5), 6) + resize(s_h6(9 downto 9), 6);
            end if;
        end if;
    end process;

end architecture papercraft;
