-- morsel.vhd
--
-- MORSEL -- the whole screen is one chocolate-chip cookie, and the video is
-- baked into it.
--
-- Forked from the single "choc-chip cookie" swatch inside SUGARCOAT, which
-- was a 4-way-flipped triangle in an 8/16/32/64 px cell.  Here that one
-- material becomes the entire program, and the chip itself is rebuilt from a
-- 3-D model:
--
--   * A real morsel (flat circular base, sides bulging up, tip curling over)
--     is photographed from 8 different 3-D orientations by genchips.py and
--     each SILHOUETTE stored as a polar radius table R(theta), 128 steps.
--     Variant 0 is the classic side-on teardrop -- flat bottom, rounded
--     shoulders, hooked tip; variant 7 is nearly top-down -- a round chip
--     with a small point off one side.  K2 SHAPE slides which part of that
--     range the chips are drawn from.
--   * Every chip is rotated by a free 128-step angle (a subtract on the angle
--     index, so rotation is free and continuous), size-jittered +/-19%, and
--     position-jittered as far inside its cell as it can go without clipping.
--   * A rim light (fixed upper-left) shades each chip: a dome gradient over
--     the body, a tight specular glint on the lit shoulder, a dark contact
--     edge on the far side, and a soft shadow thrown onto the dough beside it.
--   * Chips and dough both carry fine hash grain, so nothing is a flat fill.
--
-- The picture is baked in three ways: the dough TONE follows the video luma
-- pixel-for-pixel (fine detail); a per-cell luma sample drives either the chip
-- DENSITY (S7 Density -- chips where the picture is white, none on black: the
-- coarse halftone that makes a face read across the room) or each chip's
-- SIZE -- none on black, full on white (S7 Size); and S10 CRACKS splits the
-- crust along the picture's hard edges.  S9 flips the polarity, S8 lets the
-- dough take the video's chroma.  P12 is chip density over its whole travel.
--
-- Anti-lattice: a plain cell grid reads as rows of dots, and per-cell jitter
-- can never fix that -- a chip may only wander as far as the slack left in
-- its own cell, which is nearly nothing once the chips are large.  So every
-- cell COLUMN is slid vertically by its own pseudo-random phase.  The cell
-- boundaries move with the chip, nothing is ever clipped, and the rows are
-- gone.
--
-- Pipeline (streaming, C_LATENCY = 23):
--   1-5   cell lattice: column index -> column hash -> vertical phase -> cell
--         row, in-cell coordinates
--   6-9   cell hash -> rotation / variant / size / jitter / presence, and the
--         per-cell luma sample (ping-pong cell buffer, one cell row of lag)
--   10-12 polar: |cx|,|cy| -> C_RTAB -> exact radius and octant fraction ->
--         128-step screen angle
--   13-16 C_SHAPE silhouette radius, C_COS rim light, register slice, then
--         the size multiply (the ROM's 2.15 ns clk-to-q needs that slice)
--   17-18 signed distance inside the silhouette; coverage and shading
--         DECISIONS (compares and muxes only)
--   19    one shading add, one dough add, chip and dough colours
--   20    alignment slot (held the v0.2.0 drop-layer select)
--   21-22 alpha blend over the dough, composite + blanking gate
-- Multiplies (HX4K has no DSP): the size scale, the bake ramp, and the small
-- noise gains.  Everything else is compares, shifts and table reads.
--
-- Timing (HD needs 74.25 MHz): the first build ran at 57 MHz and every fix
-- came from profiling the nextpnr critical path, never from guessing.
--   1. The dough stage did two grain multiplies and five adds in one cycle.
--      The grain now finishes 14 stages earlier (it is free-running noise, so
--      it needs no alignment), the emboss is pre-shifted at insertion, and
--      the cast shadow is pre-applied into a second offset so stage 19 picks
--      one and adds once.  57 -> 66 MHz.
--   2. The VBLANK SEQUENCER became the critical path -- per-frame logic is
--      timed at the pixel clock like everything else.  Its chains were split
--      across slots, the jitter-room calculation became C_JMAX, and the slot
--      ranges were aligned to power-of-two boundaries so a table index is
--      just the low bits of s_seq.  66 -> 73 -> 93 MHz (pre-route).
--   3. Barrel-shifting the grain coordinates straight into the hash put
--      s_scl -> shift -> hash in one cone; the shift is now registered.
--
-- Colour convention: authored in STANDARD BT.601 (U = Cb, V = Cr) and swapped
-- at both ends, because the Videomancer carries chroma U<->V swapped (same as
-- sugarcoat/gilt).  Headless BT.601 sims therefore show the cookie blue.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.all;
use work.core_pkg.all;
use work.video_stream_pkg.all;
use work.morsel_rom_pkg.all;

architecture morsel of program_top is
    -- IO-align pad: 1 register stage after the program's own output so the
    -- data_in -> data_out latency (23 + 1 = 24 clocks) is a multiple of 4,
    -- as the SDK requires; must match processing_delay_clks in the TOML.
    constant C_PROCESSING_DELAY_CLKS : natural := 24;
    signal s_io_align_in : t_video_stream_yuv444_30b;
    type t_io_align_pad is array (0 to 0) of t_video_stream_yuv444_30b;
    signal s_io_align_pad : t_io_align_pad;

    constant C_LATENCY : integer := 23;
    constant C_LIGHT   : integer := 80;      -- rim light: 225 deg (upper-left)

    ----------------------------------------------------------------------
    -- helpers
    ----------------------------------------------------------------------
    function f_cu10(v : signed) return unsigned is
    begin
        if v < 0 then
            return to_unsigned(0, 10);
        elsif v > 1023 then
            return to_unsigned(1023, 10);
        else
            return resize(unsigned(v), 10);
        end if;
    end function;

    -- alpha * (top - under), alpha 0..4: a shift-add, never a multiplier
    function f_ascale(a : unsigned(2 downto 0); under, top : unsigned(9 downto 0))
        return signed is
        variable v_dif : signed(13 downto 0);
    begin
        v_dif := resize(signed('0' & top), 14) - resize(signed('0' & under), 14);
        case a is
            when "000"  => return to_signed(0, 14);
            when "001"  => return v_dif;
            when "010"  => return shift_left(v_dif, 1);
            when "011"  => return shift_left(v_dif, 1) + v_dif;
            when others => return shift_left(v_dif, 2);
        end case;
    end function;

    -- 16-bit xor-rotate-add hash, split in two halves so neither cone is deep
    -- NOTE the rotate: without it (a xor b) depends only on x xor y, which
    -- makes every cell on a diagonal share a hash and -- worse -- collapses
    -- the column phase below to a constant.  Measured: the rotate takes the
    -- diagonal correlation from 0.29 to -0.03.
    function f_pack(x, y : unsigned(11 downto 0);
                    seed : unsigned(15 downto 0)) return unsigned is
        variable a, b : unsigned(15 downto 0);
    begin
        a := x(9 downto 0) & y(5 downto 0);
        b := y(9 downto 0) & x(5 downto 0);
        return (a xor rotate_left(b, 5)) xor seed;
    end function;

    function f_mix1(a : unsigned(15 downto 0)) return unsigned is
        variable h : unsigned(15 downto 0);
    begin
        h := a;
        h := h xor rotate_left(h, 7);
        h := h + rotate_left(h, 3);
        return h;
    end function;

    function f_mix2(a : unsigned(15 downto 0)) return unsigned is
        variable h : unsigned(15 downto 0);
    begin
        h := a;
        h := h xor rotate_left(h, 11);
        h := h + rotate_left(h, 5);
        return h;
    end function;

    ----------------------------------------------------------------------
    -- frame-latched controls + per-frame terms
    ----------------------------------------------------------------------
    signal s_k1, s_k2, s_k3 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_k4, s_k5, s_k6 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_p12 : unsigned(9 downto 0) := to_unsigned(620, 10);

    signal s_lumamod : std_logic := '1';                       -- S7 (1 = Density)
    signal s_tint    : std_logic := '0';                       -- S8
    signal s_inv     : std_logic := '0';                       -- S9
    signal s_crack   : std_logic := '0';                       -- S10
    signal s_wchip   : std_logic := '0';                       -- S11

    signal s_scl  : integer range 0 to 4 := 3;      -- cell = 8 << s_scl
    signal s_sh   : integer range 3 to 7 := 6;      -- log2(cell)
    signal s_ms   : integer range 1 to 3 := 3;      -- grain block shift
    signal s_aa   : unsigned(5 downto 0) := to_unsigned(4, 6); -- AA half-width
    -- P12 CHIPS: deadbanded fader -> chip density over the whole travel
    signal s_p12d  : unsigned(9 downto 0) := to_unsigned(820, 10);
    signal s_dens1 : unsigned(7 downto 0) := to_unsigned(205, 8);
    -- K3 Bake: how far the dough darkens
    signal s_bk    : unsigned(9 downto 0) := to_unsigned(134, 10);
    -- S10 CRACKS: edge threshold (from Relief), crack depth, lit lip
    signal s_ckt  : unsigned(8 downto 0) := to_unsigned(33, 9);
    signal s_cdep : signed(9 downto 0) := to_signed(210, 10);
    signal s_lip  : signed(9 downto 0) := to_signed(90, 10);
    signal s_szb  : unsigned(6 downto 0) := to_unsigned(62, 7);
    signal s_jmax : unsigned(3 downto 0) := (others => '0');

    -- How far a chip may wander inside its cell, indexed by Chip Size >> 2.
    -- This is clamp((126 - 1.73*szb)/4, 0, 15) -- the slack left over once the
    -- biggest silhouette at the biggest size jitter has been placed.  It is a
    -- TABLE because working it out arithmetically took a multiply and three
    -- adds, and a vblank cone is timed at the pixel clock like everything
    -- else: that one chain alone held HD at 73 MHz.
    type t_jm is array (0 to 31) of unsigned(3 downto 0);
    constant C_JMAX : t_jm := (
        to_unsigned(15, 4), to_unsigned(15, 4), to_unsigned(15, 4), to_unsigned(15, 4),
        to_unsigned(15, 4), to_unsigned(15, 4), to_unsigned(15, 4), to_unsigned(15, 4),
        to_unsigned(15, 4), to_unsigned(15, 4), to_unsigned(13, 4), to_unsigned(11, 4),
        to_unsigned(10, 4), to_unsigned(8, 4),  to_unsigned(6, 4),  to_unsigned(4, 4),
        to_unsigned(3, 4),  to_unsigned(1, 4),  to_unsigned(0, 4),  to_unsigned(0, 4),
        to_unsigned(0, 4),  to_unsigned(0, 4),  to_unsigned(0, 4),  to_unsigned(0, 4),
        to_unsigned(0, 4),  to_unsigned(0, 4),  to_unsigned(0, 4),  to_unsigned(0, 4),
        to_unsigned(0, 4),  to_unsigned(0, 4),  to_unsigned(0, 4),  to_unsigned(0, 4));

    -- Shape-window offsets: vtab(j) = min(7, vlo + C_VOFF(j)).  A table, so
    -- the slot index needs no multiply.
    type t_vo is array (0 to 7) of integer range 0 to 4;
    constant C_VOFF : t_vo := (0, 0, 1, 1, 2, 3, 3, 4);
    signal s_blo  : unsigned(9 downto 0) := to_unsigned(373, 10);
    signal s_bspan : unsigned(9 downto 0) := to_unsigned(473, 10);
    signal s_rel  : integer range 0 to 2 := 1;
    signal s_spec : unsigned(8 downto 0) := to_unsigned(190, 9);
    signal s_grain : unsigned(3 downto 0) := to_unsigned(4, 4);
    signal s_shad : unsigned(8 downto 0) := to_unsigned(60, 9);  -- cast shadow
    signal s_vlo  : unsigned(2 downto 0) := (others => '0');

    type t_sz is array (0 to 7) of unsigned(6 downto 0);
    signal s_sztab : t_sz := (others => to_unsigned(62, 7));
    type t_jt is array (0 to 15) of signed(5 downto 0);
    signal s_jtab : t_jt := (others => (others => '0'));
    type t_vt is array (0 to 7) of unsigned(2 downto 0);
    signal s_vtab : t_vt := (others => (others => '0'));

    signal s_seq : unsigned(5 downto 0) := (others => '0');

    ----------------------------------------------------------------------
    -- raster measurement
    ----------------------------------------------------------------------
    signal s_prev_vsync : std_logic := '1';
    signal s_vs_pulse   : std_logic := '0';
    signal s_avid_q     : std_logic := '0';
    signal s_xcnt       : unsigned(11 downto 0) := (others => '0');
    signal s_lcnt       : unsigned(11 downto 0) := (others => '0');
    signal s_fpar       : std_logic := '0';
    signal s_ilace      : std_logic := '0';
    signal s_newf       : std_logic := '0';     -- first active pixel pending

    ----------------------------------------------------------------------
    -- chip pipeline registers (cN_* is aligned to pipeline stage N)
    ----------------------------------------------------------------------
    signal c1_cellx, c2_cellx, c3_cellx, c4_cellx, c5_cellx
        : unsigned(11 downto 0) := (others => '0');
    signal c1_nx, c2_nx, c3_nx, c4_nx, c5_nx, c6_nx, c7_nx
        : unsigned(5 downto 0) := (others => '0');

    signal c2_hca, c3_hcol : unsigned(15 downto 0) := (others => '0');
    signal c4_yo    : unsigned(11 downto 0) := (others => '0');
    signal c5_celly : unsigned(11 downto 0) := (others => '0');
    signal c5_ny, c6_ny, c7_ny : unsigned(5 downto 0) := (others => '0');
    signal c5_top   : std_logic := '0';
    signal c6_celly0 : std_logic := '0';

    signal c6_ha, c6_hb, c7_h1, c7_h2 : unsigned(15 downto 0) := (others => '0');

    -- cell-luma ping-pong buffers (one cell row of lag, so a chip never
    -- changes its mind about existing part-way down its own body)
    type t_cbuf is array (0 to 255) of std_logic_vector(7 downto 0);
    signal cbuf0, cbuf1 : t_cbuf;
    signal cb0_q, cb1_q : std_logic_vector(7 downto 0) := (others => '0');
    signal cacc : unsigned(14 downto 0) := (others => '0');
    signal c7_cluma : unsigned(7 downto 0) := (others => '0');

    signal c8_pres  : unsigned(7 downto 0) := (others => '0');
    signal c8_rot, c9_rot, c10_rot, c11_rot, c12_rot
        : unsigned(6 downto 0) := (others => '0');
    signal c8_var, c9_var, c10_var, c11_var, c12_var
        : unsigned(2 downto 0) := (others => '0');
    signal c8_szi   : unsigned(2 downto 0) := (others => '0');
    signal c8_cx, c8_cy : signed(7 downto 0) := (others => '0');
    signal c8_milk : std_logic := '0';
    signal c8_l0, c9_ls : unsigned(7 downto 0) := (others => '0');
    signal c10_szp : unsigned(6 downto 0) := (others => '0');
    -- chip body luma: hash dark / milk
    signal c9_tone, c10_tone, c11_tone, c12_tone, c13_tone, c14_tone,
           c15_tone, c16_tone : unsigned(8 downto 0) := to_unsigned(148, 9);
    signal c8_white, c9_white, c10_white, c11_white, c12_white, c13_white,
           c14_white, c15_white, c16_white : std_logic := '0';

    signal c9_pres, c10_pres, c10_thr : unsigned(7 downto 0) := (others => '0');
    signal c11_present, c12_present, c13_present,
           c14_present, c15_present, c16_present : std_logic := '0';
    signal c9_szc, c10_szc, c11_szc, c12_szc, c13_szc, c14_szc
        : unsigned(6 downto 0) := (others => '0');
    signal c9_ax, c9_ay : unsigned(5 downto 0) := (others => '0');
    signal c9_px, c9_py : std_logic := '0';
    signal c10_px, c10_py, c10_sw, c10_hi : std_logic := '0';
    signal c11_px, c11_py, c11_sw, c11_hi : std_logic := '0';
    signal c10_addr : unsigned(9 downto 0) := (others => '0');
    signal c11_rq   : unsigned(11 downto 0) := (others => '0');

    -- pixel radius (quarter cell-units) vs the silhouette radius at this angle
    signal c12_pr, c13_pr, c14_pr, c15_pr : unsigned(8 downto 0) := (others => '0');
    signal c12_a7   : unsigned(6 downto 0) := (others => '0');
    signal c13_sadr : unsigned(9 downto 0) := (others => '0');
    signal c13_cadr : unsigned(6 downto 0) := (others => '0');
    signal c14_sq, c14b_sq : unsigned(7 downto 0) := (others => '0');
    signal c14b_szc : unsigned(6 downto 0) := (others => '0');
    signal c14b_pr  : unsigned(8 downto 0) := (others => '0');
    signal c14b_cq  : signed(7 downto 0) := (others => '0');
    signal c14b_present, c14b_white : std_logic := '0';
    signal c14b_tone : unsigned(8 downto 0) := to_unsigned(148, 9);
    signal c14_cq, c15_lit, c16_lit, c17_lit : signed(7 downto 0) := (others => '0');
    signal c15_sr, c16_sr : unsigned(8 downto 0) := (others => '0');
    signal c16_d    : signed(10 downto 0) := (others => '0');

    -- 17 is all compares and muxes; the shading ARITHMETIC is stage 18.  The
    -- band shift and the Relief shift are folded into ONE index (shade =
    -- lit >> (band - relief)) so stage 18 is a single mux plus one add.
    signal c17_alpha, c18_alpha : unsigned(2 downto 0) := (others => '0');
    signal c17_bsh   : integer range 0 to 4 := 2;     -- shift = c17_bsh - 1
    signal c17_ssel  : unsigned(1 downto 0) := (others => '0');
    signal c17_shadow, c18_shadow : std_logic := '0';
    signal c17_white : std_logic := '0';
    signal c18_white : std_logic := '0';
    signal c17_tone, c18_tone : unsigned(8 downto 0) := to_unsigned(148, 9);
    signal c19_alpha, c20_alpha : unsigned(2 downto 0) := (others => '0');
    signal c18_shade : signed(11 downto 0) := (others => '0');

    signal c18_basetex : signed(12 downto 0) := (others => '0');
    signal c18_wh, c19_wh, c20_twh : std_logic := '0';
    signal c19_cy, c20_ty : unsigned(9 downto 0) := (others => '0');
    signal c19_dy, c19_du, c19_dv : unsigned(9 downto 0) := (others => '0');
    signal c20_dy, c20_du, c20_dv : unsigned(9 downto 0) := (others => '0');
    signal c21_dy, c21_u, c21_v : unsigned(9 downto 0) := (others => '0');
    signal c21_my : signed(13 downto 0) := (others => '0');
    signal c22_y, c22_u, c22_v : unsigned(9 downto 0) := (others => '0');


    ----------------------------------------------------------------------
    -- dough: emboss line RAM + surface noise
    ----------------------------------------------------------------------
    type t_lram is array (0 to 2047) of std_logic_vector(7 downto 0);
    signal lram  : t_lram;
    signal lb_q  : std_logic_vector(7 downto 0) := (others => '0');
    signal d1_y0, d1_y1 : unsigned(7 downto 0) := (others => '0');
    signal d2_gx, d2_gy : signed(8 downto 0) := (others => '0');
    signal d3_emb  : signed(7 downto 0) := (others => '0');
    signal d3_ax, d3_ay : unsigned(7 downto 0) := (others => '0');
    signal d4_mag  : unsigned(8 downto 0) := (others => '0');
    signal d5_crk, d6_crk : std_logic := '0';
    signal s_xcnt_q : unsigned(11 downto 0) := (others => '0');
    -- pre-shifted by Relief at INSERTION, so the shift is not in the cone
    -- that finally adds it to the dough tone
    signal d4_embs : signed(9 downto 0) := (others => '0');
    type t_embsr is array (0 to 13) of signed(9 downto 0);
    signal emb_sr : t_embsr := (others => (others => '0'));

    -- surface noise: only ever has to be a stable function of (x,y), so it is
    -- taken from the live counters and needs no delay line of its own.  The
    -- grain multiplies happen HERE, far from the dough adder.
    signal nz_xs, nz_ys : unsigned(11 downto 0) := (others => '0');
    signal nz_a1, nz_b1, nz_a2, nz_b2 : unsigned(15 downto 0) := (others => '0');
    signal nz_g1, nz_g2 : signed(8 downto 0) := (others => '0');
    signal nz_pore : std_logic := '0';
    signal nz_o    : signed(8 downto 0) := (others => '0');   -- total grain
    signal nz_tex  : signed(5 downto 0) := (others => '0');   -- chip grain
    signal d17_prd : unsigned(17 downto 0) := (others => '0');
    signal d18_base : unsigned(9 downto 0) := (others => '0');
    signal d18_sfc0, d18_sfc1 : signed(11 downto 0) := (others => '0');

    ----------------------------------------------------------------------
    -- video delay (internal standard BT.601: u = Cb, v = Cr)
    ----------------------------------------------------------------------
    type t_sr is array (0 to 18) of std_logic_vector(9 downto 0);
    signal s_y_sr, s_u_sr, s_v_sr : t_sr := (others => (others => '0'));

    signal s_avid_sr    : std_logic_vector(0 to C_LATENCY - 1) := (others => '0');
    signal s_hsync_n_sr : std_logic_vector(0 to C_LATENCY - 1) := (others => '1');
    signal s_vsync_n_sr : std_logic_vector(0 to C_LATENCY - 1) := (others => '1');
    signal s_field_n_sr : std_logic_vector(0 to C_LATENCY - 1) := (others => '0');

begin

    ------------------------------------------------------------------------
    -- raster measurement
    ------------------------------------------------------------------------
    p_measure : process(clk)
    begin
        if rising_edge(clk) then
            s_prev_vsync <= data_in.vsync_n;
            s_vs_pulse   <= '0';
            if data_in.vsync_n = '0' and s_prev_vsync = '1' then
                s_vs_pulse <= '1';
            end if;

            s_avid_q <= data_in.avid;
            if data_in.avid = '1' then
                s_xcnt <= s_xcnt + 1;
            elsif s_avid_q = '1' then
                s_xcnt <= (others => '0');
                s_lcnt <= s_lcnt + 1;
            end if;
            -- Interlace = field_n alternates from one field to the next.  It
            -- is judged at the FIRST ACTIVE PIXEL of each field, never at the
            -- vsync edge: analog vsync is serrated (several falling edges per
            -- field), and comparing at every edge made the second edge of a
            -- field compare it with itself and clear s_ilace -- which quietly
            -- disabled the one-field cell refresh on interlaced SD sources.
            if data_in.avid = '1' and s_newf = '1' then
                s_newf <= '0';
                s_fpar <= data_in.field_n;
                if data_in.field_n /= s_fpar then s_ilace <= '1';
                else                              s_ilace <= '0'; end if;
            end if;
            if s_vs_pulse = '1' then            -- idempotent: safe per edge
                s_lcnt <= (others => '0');
                s_newf <= '1';
            end if;
        end if;
    end process p_measure;

    ------------------------------------------------------------------------
    -- per-frame control latch + vblank sequencer
    --
    -- Everything with a multiply or a ladder in it lives here, one item per
    -- vblank cycle, so the pixel path only ever sees a table read or a mux.
    ------------------------------------------------------------------------
    p_frame : process(clk)
        variable v_sj   : integer range -32 to 31;
        variable v_jt   : signed(5 downto 0);
        variable v_c    : integer range -256 to 1023;
        variable v_m20  : unsigned(19 downto 0);
    begin
        if rising_edge(clk) then
            if s_vs_pulse = '1' then
                s_k1  <= unsigned(registers_in(0));
                s_k2  <= unsigned(registers_in(1));
                s_k3  <= unsigned(registers_in(2));
                s_k4  <= unsigned(registers_in(3));
                s_k5  <= unsigned(registers_in(4));
                s_k6  <= unsigned(registers_in(5));
                s_p12 <= unsigned(registers_in(7));
                s_lumamod <= registers_in(6)(0);          -- S7
                s_tint    <= registers_in(6)(1);          -- S8
                s_inv     <= registers_in(6)(2);          -- S9
                s_crack   <= registers_in(6)(3);          -- S10
                s_wchip   <= registers_in(6)(4);          -- S11
                s_seq <= to_unsigned(63, 6);
            elsif s_seq /= 0 and data_in.avid = '0' then
                -- Slot ranges are aligned to power-of-two boundaries so the
                -- table index IS the low bits of s_seq: no subtract, and the
                -- range decode is bit-matching.  Nothing in here multiplies by
                -- a non-constant either -- a vblank cone is timed at the pixel
                -- clock, and this sequencer was the last thing capping HD.
                case to_integer(s_seq) is
                    when 63 =>
                        -- K1 SCALE: cell size 8/16/32/64/128 px
                        if    s_k1 < 205 then s_scl <= 0;
                        elsif s_k1 < 410 then s_scl <= 1;
                        elsif s_k1 < 640 then s_scl <= 2;
                        elsif s_k1 < 900 then s_scl <= 3;
                        else                  s_scl <= 4; end if;
                        -- K2 SHAPE: start of the 3-D orientation window
                        -- resize BEFORE shifting: shift_left on an unsigned
                        -- keeps the operand's width and throws the top bits
                        -- away, so shifting first silently computes mod 1024
                        -- (this made K2 a no-op and K6 cycle -- see SUMMARY)
                        v_m20 := shift_left(resize(s_k2, 20), 2)
                                 + resize(s_k2, 20);            -- k2 * 5
                        s_vlo <= v_m20(12 downto 10);
                    when 62 =>
                        -- matching anti-alias half-width: one screen pixel
                        -- expressed in the normalised 1/4-cell-unit space
                        s_sh <= 3 + s_scl;
                        if s_scl >= 2 then s_ms <= 3; else s_ms <= 1 + s_scl; end if;
                        case s_scl is
                            when 0      => s_aa <= to_unsigned(32, 6);
                            when 1      => s_aa <= to_unsigned(16, 6);
                            when 2      => s_aa <= to_unsigned(8, 6);
                            when 3      => s_aa <= to_unsigned(4, 6);
                            when others => s_aa <= to_unsigned(2, 6);
                        end case;
                    when 61 =>
                        -- K6 CHIP SIZE.  64 = the morsel exactly as modelled;
                        -- capped at 76 so the largest silhouette plus its size
                        -- jitter still fits inside a half cell.  (k6*56)>>10
                        -- written as ((k6<<3)-k6)>>7: one subtract.
                        v_m20 := shift_left(resize(s_k6, 20), 3)
                                 - resize(s_k6, 20);            -- k6 * 7
                        s_szb <= to_unsigned(20 + to_integer(v_m20(12 downto 7)), 7);
                    when 60 =>
                        s_jmax <= C_JMAX(to_integer(s_szb(6 downto 2)));
                    when 40 to 47 =>
                        -- size jitter: szb * (1 + (j-4)/32), built from shifts
                        case to_integer(s_seq(2 downto 0)) is
                            when 0 => v_sj := -to_integer(shift_right(s_szb, 3));
                            when 1 => v_sj := -to_integer(shift_right(s_szb, 4))
                                              - to_integer(shift_right(s_szb, 5));
                            when 2 => v_sj := -to_integer(shift_right(s_szb, 4));
                            when 3 => v_sj := -to_integer(shift_right(s_szb, 5));
                            when 5 => v_sj :=  to_integer(shift_right(s_szb, 5));
                            when 6 => v_sj :=  to_integer(shift_right(s_szb, 4));
                            when 7 => v_sj :=  to_integer(shift_right(s_szb, 4))
                                              + to_integer(shift_right(s_szb, 5));
                            when others => v_sj := 0;
                        end case;
                        s_sztab(to_integer(s_seq(2 downto 0))) <=
                            to_unsigned(to_integer(s_szb) + v_sj, 7);
                    when 39 =>
                        -- S10 CRACKS threshold: more Relief, more cracks
                        s_ckt <= to_unsigned(52 - to_integer(s_k4(9 downto 5)), 9);
                    when 38 =>
                        -- DEADBAND: the fader's bottom ADC bits dither every
                        -- frame, and presence is a hard compare -- without
                        -- this every cell whose hash sits on the threshold
                        -- toggles at frame rate.  Compared one bit WIDER than
                        -- the operands (the old 8-bit `dens + 1` wrapped to 0
                        -- at the top of the fader and let it flip 254/255).
                        if resize(s_p12, 11) > resize(s_p12d, 11) + 6
                           or resize(s_p12, 11) + 6 < resize(s_p12d, 11) then
                            s_p12d <= s_p12;
                        end if;
                    when 36 =>
                        -- P12 CHIPS over the whole fader: plain dough at 0,
                        -- every (white) cell at the top
                        s_dens1 <= s_p12d(9 downto 2);
                    when 16 to 31 =>
                        -- position jitter: +/- jmax * {1, 3/4, 1/2, 1/4, 1/8},
                        -- every level one shift-add, and the 16 entries sum to
                        -- zero so the scatter stays centred
                        case to_integer(s_seq(3 downto 0)) is
                            when 0  => v_jt := -signed(resize(s_jmax, 6));
                            when 1  => v_jt := -signed(resize(shift_right(s_jmax, 1)
                                                + shift_right(s_jmax, 2), 6));
                            when 2  => v_jt := -signed(resize(shift_right(s_jmax, 1), 6));
                            when 3  => v_jt := -signed(resize(shift_right(s_jmax, 2), 6));
                            when 4  => v_jt := -signed(resize(shift_right(s_jmax, 3), 6));
                            when 5  => v_jt :=  signed(resize(shift_right(s_jmax, 3), 6));
                            when 6  => v_jt :=  signed(resize(shift_right(s_jmax, 2), 6));
                            when 7  => v_jt :=  signed(resize(shift_right(s_jmax, 1), 6));
                            when 8  => v_jt :=  signed(resize(shift_right(s_jmax, 1)
                                                + shift_right(s_jmax, 2), 6));
                            when 9  => v_jt :=  signed(resize(s_jmax, 6));
                            when 10 => v_jt := -signed(resize(shift_right(s_jmax, 1)
                                                + shift_right(s_jmax, 2), 6));
                            when 11 => v_jt :=  signed(resize(shift_right(s_jmax, 1), 6));
                            when 12 => v_jt := -signed(resize(shift_right(s_jmax, 2), 6));
                            when 13 => v_jt :=  signed(resize(shift_right(s_jmax, 1)
                                                + shift_right(s_jmax, 2), 6));
                            when 14 => v_jt := -signed(resize(shift_right(s_jmax, 1), 6));
                            when others => v_jt := signed(resize(shift_right(s_jmax, 2), 6));
                        end case;
                        s_jtab(to_integer(s_seq(3 downto 0))) <= v_jt;
                    when 8 to 15 =>
                        -- which slice of the 8 modelled 3-D orientations the
                        -- hash may draw from: low = side-on flat-bottomed
                        -- teardrops, high = round chips with a small point
                        v_c := to_integer(s_vlo) + C_VOFF(to_integer(s_seq(2 downto 0)));
                        if v_c > 7 then v_c := 7; end if;
                        s_vtab(to_integer(s_seq(2 downto 0))) <= to_unsigned(v_c, 3);

                    when 37 =>
                        -- bake depth k3/4 + k3/16 (0..319), one add per slot
                        s_bk <= resize(s_k3(9 downto 2), 10)
                                + resize(s_k3(9 downto 4), 10);
                    when 7 =>
                        -- S10 crack depth and the lit lip, with Relief
                        if s_k4 >= 683 then
                            s_cdep <= to_signed(280, 10); s_lip <= to_signed(120, 10);
                        elsif s_k4 >= 341 then
                            s_cdep <= to_signed(210, 10); s_lip <= to_signed(90, 10);
                        else
                            s_cdep <= to_signed(140, 10); s_lip <= to_signed(60, 10);
                        end if;
                    when 6 =>
                        -- K3 BAKE: pale golden dough -> dark baked.  Both ends
                        -- stay cookie-coloured; the chips carry the contrast.
                        -- (v0.2.2: reaches ~25% darker at the top)
                        s_blo <= to_unsigned(480 - to_integer(s_bk), 10);
                    when 5 =>
                        s_bspan <= to_unsigned(420 + to_integer(s_k3(9 downto 3)), 10);
                    when 4 =>
                        if    s_k4 >= 683 then s_rel <= 2;
                        elsif s_k4 >= 341 then s_rel <= 1;
                        else                   s_rel <= 0; end if;
                    when 3 =>
                        -- (k4*320)>>10 = (k4*5)>>4: one add, not a multiply
                        v_m20 := shift_left(resize(s_k4, 20), 2)
                                 + resize(s_k4, 20);            -- k4 * 5
                        s_spec <= v_m20(12 downto 4);
                    when 2 =>
                        s_grain <= resize(s_k5(9 downto 7), 4);
                    when 1 =>
                        s_shad <= shift_left(to_unsigned(30, 9), s_rel);
                    when others =>
                        null;
                end case;
                s_seq <= s_seq - 1;
            end if;
        end if;
    end process p_frame;

    ------------------------------------------------------------------------
    -- CHIP PIPELINE
    ------------------------------------------------------------------------
    p_chip : process(clk)
        variable v_nx, v_ny   : unsigned(5 downto 0);
        variable v_sub        : unsigned(3 downto 0);
        variable v_a          : unsigned(7 downto 0);
        variable v_mx, v_mn   : unsigned(5 downto 0);
        variable v_mxs, v_mns : unsigned(4 downto 0);
        variable v_prod       : unsigned(15 downto 0);
        variable v_lm         : unsigned(7 downto 0);
        variable v_thr        : unsigned(15 downto 0);
        variable v_sel        : std_logic_vector(2 downto 0);
        variable v_band       : integer range 1 to 3;
        variable v_sh0        : signed(11 downto 0);
        variable v_vo         : unsigned(11 downto 0);
        variable v_ls         : unsigned(8 downto 0);
        variable v_szp        : unsigned(14 downto 0);
    begin
        if rising_edge(clk) then

            ------------------------------------------------------------
            -- 1: cell column, in-cell x, cell-centre-column flag
            ------------------------------------------------------------
            c1_cellx <= shift_right(s_xcnt, s_sh);
            case s_scl is
                when 0      => v_nx := s_xcnt(2 downto 0) & "000";
                when 1      => v_nx := s_xcnt(3 downto 0) & "00";
                when 2      => v_nx := s_xcnt(4 downto 0) & '0';
                when 3      => v_nx := s_xcnt(5 downto 0);
                when others => v_nx := s_xcnt(6 downto 1);
            end case;
            c1_nx <= v_nx;

            ------------------------------------------------------------
            -- 2-3: column hash (this column's vertical phase)
            ------------------------------------------------------------
            c2_hca  <= f_mix1(f_pack(c1_cellx, c1_cellx + 733, x"13D7"));
            c3_hcol <= f_mix2(c2_hca);

            ------------------------------------------------------------
            -- 4: slide this whole column down by its own phase.  The cell
            -- boundaries move with it, so nothing is clipped -- this is what
            -- removes the horizontal rows a plain lattice produces.
            ------------------------------------------------------------
            if s_sh >= 6 then
                v_vo := shift_left(resize(c3_hcol(8 downto 3), 12), s_sh - 6);
            else
                v_vo := shift_right(resize(c3_hcol(8 downto 3), 12), 6 - s_sh);
            end if;
            c4_yo <= s_lcnt + v_vo;

            ------------------------------------------------------------
            -- 5: cell row + in-cell y
            ------------------------------------------------------------
            c5_celly <= shift_right(c4_yo, s_sh);
            case s_scl is
                when 0      => v_ny := c4_yo(2 downto 0) & "000";
                when 1      => v_ny := c4_yo(3 downto 0) & "00";
                when 2      => v_ny := c4_yo(4 downto 0) & '0';
                when 3      => v_ny := c4_yo(5 downto 0);
                when others => v_ny := c4_yo(6 downto 1);
            end case;
            c5_ny <= v_ny;
            if v_ny = 0 then c5_top <= '1'; else c5_top <= '0'; end if;

            ------------------------------------------------------------
            -- 6-7: cell hash (two 16-bit mixes give the 31 bits a chip needs)
            ------------------------------------------------------------
            c6_ha <= f_mix1(f_pack(c5_cellx, c5_celly, x"5A3C"));
            c6_hb <= f_mix1(f_pack(c5_cellx, c5_celly, x"9E37"));
            c7_h1 <= f_mix2(c6_ha);
            c7_h2 <= f_mix2(c6_hb);
            c6_celly0 <= c5_celly(0);

            -- pick the cell-luma bank the PREVIOUS cell row wrote
            if c6_celly0 = '0' then c7_cluma <= unsigned(cb1_q);
            else                    c7_cluma <= unsigned(cb0_q); end if;

            ------------------------------------------------------------
            -- 8: unpack the cell's chip
            ------------------------------------------------------------
            c8_pres  <= c7_h1(7 downto 0);
            c8_rot   <= c7_h1(14 downto 8);
            c8_var   <= s_vtab(to_integer(c7_h2(2 downto 0)));
            c8_szi   <= c7_h2(5 downto 3);
            c8_cx    <= (signed(resize(c7_nx, 8)) - 32)
                        - resize(s_jtab(to_integer(c7_h2(9 downto 6))), 8);
            c8_cy    <= (signed(resize(c7_ny, 8)) - 32)
                        - resize(s_jtab(to_integer(c7_h2(13 downto 10))), 8);
            c8_milk  <= c7_h2(14);
            c8_white <= c7_h2(15);
            -- The cell's whiteness, measured from video black (8-bit 16) so
            -- black really is nothing.  Density mode: it scales the chance of
            -- a chip; Size mode: it scales the chip.  It is the held
            -- whole-cell average, so a still picture never moves a chip.
            if c7_cluma > 16 then c8_l0 <= c7_cluma - 16;
            else                  c8_l0 <= (others => '0'); end if;

            ------------------------------------------------------------
            -- 9: whiteness 0..255, the size, and the first half of the polar
            --    conversion (presence itself is decided at stage 11)
            ------------------------------------------------------------
            -- Presence is a plain compare -- a chip is either there or it is
            -- not.  In Density mode its SIZE is hash + Chip Size only; in Size
            -- mode the picture scales it, but only through the held whole-cell
            -- luma, never anything that wobbles on a still.  Everything that
            -- made this compare unstable is dealt with at the source: see
            -- p_cellbuf.
            c9_pres <= c8_pres;
            c9_szc <= s_sztab(to_integer(c8_szi));
            if c8_milk = '1' then c9_tone <= to_unsigned(196, 9);
            else                  c9_tone <= to_unsigned(148, 9); end if;
            -- black..white (16..235) -> 0..255: x * (1 + 1/8 + 1/32), clamped;
            -- S9 flips it (255 - x = not x)
            v_ls := resize(c8_l0, 9) + resize(shift_right(c8_l0, 3), 9)
                    + resize(shift_right(c8_l0, 5), 9);
            if v_ls(8) = '1' then v_lm := (others => '1');
            else                  v_lm := v_ls(7 downto 0); end if;
            if s_inv = '1' then c9_ls <= not v_lm;
            else                c9_ls <= v_lm; end if;

            if c8_cx < 0 then c9_ax <= resize(unsigned(-c8_cx), 6); c9_px <= '0';
            else              c9_ax <= resize(unsigned(c8_cx), 6);  c9_px <= '1';
            end if;
            if c8_cy < 0 then c9_ay <= resize(unsigned(-c8_cy), 6); c9_py <= '0';
            else              c9_ay <= resize(unsigned(c8_cy), 6);  c9_py <= '1';
            end if;

            ------------------------------------------------------------
            -- 10: min/max + the >=32 halve, forming the C_RTAB address
            ------------------------------------------------------------
            if c9_ay > c9_ax then
                v_mx := c9_ay; v_mn := c9_ax; c10_sw <= '1';
            else
                v_mx := c9_ax; v_mn := c9_ay; c10_sw <= '0';
            end if;
            if v_mx >= 32 then
                v_mxs := v_mx(5 downto 1); v_mns := v_mn(5 downto 1);
                c10_hi <= '1';
            else
                v_mxs := v_mx(4 downto 0); v_mns := v_mn(4 downto 0);
                c10_hi <= '0';
            end if;
            c10_addr <= v_mns & v_mxs;

            ------------------------------------------------------------
            -- 11: C_RTAB -- exact radius*4 and the octant fraction, one read
            ------------------------------------------------------------
            c11_rq <= C_RTAB(to_integer(c10_addr));

            ------------------------------------------------------------
            -- 12: radius + 128-step screen angle (from +x toward +y)
            ------------------------------------------------------------
            if c11_hi = '1' then
                c12_pr <= c11_rq(11 downto 4) & '0';
            else
                c12_pr <= '0' & c11_rq(11 downto 4);
            end if;
            v_sub := c11_rq(3 downto 0);
            v_sel := c11_px & c11_py & c11_sw;
            case v_sel is
                when "110"  => v_a := to_unsigned(0, 8) + v_sub;
                when "111"  => v_a := to_unsigned(32, 8) - v_sub;
                when "011"  => v_a := to_unsigned(32, 8) + v_sub;
                when "010"  => v_a := to_unsigned(64, 8) - v_sub;
                when "000"  => v_a := to_unsigned(64, 8) + v_sub;
                when "001"  => v_a := to_unsigned(96, 8) - v_sub;
                when "101"  => v_a := to_unsigned(96, 8) + v_sub;
                when others => v_a := to_unsigned(128, 8) - v_sub;
            end case;
            c12_a7 <= v_a(6 downto 0);

            ------------------------------------------------------------
            -- 13: rotate the SHAPE lookup (free: a subtract on the angle
            --     index) and aim the rim light, which is fixed in screen
            --     space and so uses the UNrotated angle
            ------------------------------------------------------------
            c13_sadr <= c12_var & (c12_a7 - c12_rot);
            c13_cadr <= c12_a7 - to_unsigned(C_LIGHT, 7);

            ------------------------------------------------------------
            -- 14: silhouette radius + rim light cosine
            ------------------------------------------------------------
            c14_sq <= C_SHAPE(to_integer(c13_sadr));
            c14_cq <= C_COS(to_integer(c13_cadr));

            ------------------------------------------------------------
            -- 15: apply this chip's size.  C_SHAPE's BRAM clk-to-q is 2.15 ns
            --     and feeding it straight into the multiply left only 0.8 MHz
            --     of margin, so the ROM output gets its own register slice.
            ------------------------------------------------------------
            v_prod := resize(c14b_sq * c14b_szc, 16);
            if v_prod(15 downto 6) > 511 then
                c15_sr <= to_unsigned(511, 9);
            else
                c15_sr <= v_prod(14 downto 6);
            end if;

            ------------------------------------------------------------
            -- 16: signed distance inside the silhouette
            ------------------------------------------------------------
            c16_d  <= resize(signed('0' & c15_sr), 11)
                      - resize(signed('0' & c15_pr), 11);
            c16_sr <= c15_sr;

            ------------------------------------------------------------
            -- 17: coverage (5-step AA) and the shading DECISIONS.  Nothing
            --     arithmetic happens here -- the dome band and the Relief
            --     gain are folded into one shift index so stage 18 is a
            --     single mux plus one add.
            ------------------------------------------------------------
            if c16_present = '0' then
                c17_alpha <= "000";
            elsif c16_d >= signed('0' & resize(s_aa, 10)) then
                c17_alpha <= "100";
            elsif c16_d >= signed('0' & resize(s_aa(5 downto 1), 10)) then
                c17_alpha <= "011";
            elsif c16_d >= 0 then
                c17_alpha <= "010";
            elsif c16_d >= -signed('0' & resize(s_aa(5 downto 1), 10)) then
                c17_alpha <= "001";
            else
                c17_alpha <= "000";
            end if;

            -- dome: the surface normal swings outward toward the rim, so the
            -- lit side brightens and the far side darkens near the edge.
            -- band shift is 1 (rim) / 2 / 3 (core); Relief shifts back up.
            if c16_d < signed('0' & resize(c16_sr(8 downto 3), 10)) then
                v_band := 1;
            elsif c16_d < signed('0' & resize(c16_sr(8 downto 2), 10)) then
                v_band := 2;
            else
                v_band := 3;
            end if;
            if v_band - s_rel < -1 then c17_bsh <= 0;
            elsif v_band - s_rel > 3 then c17_bsh <= 4;
            else                         c17_bsh <= v_band - s_rel + 1;
            end if;

            -- a tight glint on the lit shoulder, a dark contact edge opposite
            if c16_d < signed('0' & resize(c16_sr(8 downto 4), 10)) then
                if    c16_lit > 104 then c17_ssel <= "01";
                elsif c16_lit < -80 then c17_ssel <= "10";
                else                     c17_ssel <= "00"; end if;
            else
                c17_ssel <= "00";
            end if;

            -- the shadow this chip throws onto the dough beside it
            if c16_present = '1' and c16_d < 0
               and c16_d > -signed('0' & resize(s_aa & "00", 10))
               and c16_lit < -50 then
                c17_shadow <= '1';
            else
                c17_shadow <= '0';
            end if;
            c17_tone  <= c16_tone;
            c17_white <= c16_white;

            ------------------------------------------------------------
            -- 18: the one shading add
            ------------------------------------------------------------
            case c17_bsh is
                when 0      => v_sh0 := shift_left(resize(c17_lit, 12), 1);
                when 1      => v_sh0 := resize(c17_lit, 12);
                when 2      => v_sh0 := shift_right(resize(c17_lit, 12), 1);
                when 3      => v_sh0 := shift_right(resize(c17_lit, 12), 2);
                when others => v_sh0 := shift_right(resize(c17_lit, 12), 3);
            end case;
            case c17_ssel is
                when "01"   => c18_shade <= v_sh0 + signed('0' & resize(s_spec, 11));
                when "10"   => c18_shade <= v_sh0 - 60;
                when others => c18_shade <= v_sh0;
            end case;
            c18_alpha  <= c17_alpha;
            c18_shadow <= c17_shadow;
            c18_tone   <= c17_tone;
            c18_white  <= c17_white;
            c19_alpha  <= c18_alpha;

            ------------------------------------------------------------
            -- stage carries
            ------------------------------------------------------------
            c2_cellx <= c1_cellx;  c3_cellx <= c2_cellx;
            c4_cellx <= c3_cellx;  c5_cellx <= c4_cellx;
            c2_nx <= c1_nx; c3_nx <= c2_nx; c4_nx <= c3_nx; c5_nx <= c4_nx;
            c6_nx <= c5_nx; c7_nx <= c6_nx;
            c6_ny <= c5_ny; c7_ny <= c6_ny;
            c9_rot <= c8_rot;   c10_rot <= c9_rot;
            c11_rot <= c10_rot; c12_rot <= c11_rot;
            c9_var <= c8_var;   c10_var <= c9_var;
            c11_var <= c10_var; c12_var <= c11_var;
            c10_tone <= c9_tone; c11_tone <= c10_tone; c12_tone <= c11_tone;
            c13_tone <= c12_tone; c14_tone <= c13_tone;
            c14b_tone <= c14_tone; c15_tone <= c14b_tone; c16_tone <= c15_tone;
            c9_white <= c8_white; c10_white <= c9_white; c11_white <= c10_white;
            c12_white <= c11_white; c13_white <= c12_white;
            c14_white <= c13_white; c14b_white <= c14_white;
            c15_white <= c14b_white;
            c16_white <= c15_white;
            -- PRESENCE.  Density mode: a cell's chance of a chip is its
            -- whiteness x P12 -- black never gets one, white gets P12's rate
            -- (S9 flips it).  Size mode: P12 alone picks the cells and the
            -- luma sets the size, so a zero-size chip is absent.  One
            -- multiply on its own stage, one compare after it.
            v_thr := c9_ls * s_dens1;
            if s_lumamod = '1' then c10_thr <= v_thr(15 downto 8);
            else                    c10_thr <= s_dens1; end if;
            c10_pres <= c9_pres;
            if c10_pres < c10_thr and (s_lumamod = '1' or c10_szp /= 0) then
                c11_present <= '1';
            else
                c11_present <= '0';
            end if;
            c12_present <= c11_present; c13_present <= c12_present;
            c14_present <= c13_present; c14b_present <= c14_present;
            c15_present <= c14b_present;
            c16_present <= c15_present;
            -- size x luma (Size mode): a multiply on a stage of its own, the
            -- mode mux and the no-chip test one stage later
            v_szp := c9_szc * c9_ls;
            c10_szp <= v_szp(14 downto 8);
            c10_szc <= c9_szc;
            if s_lumamod = '1' then c11_szc <= c10_szc;
            else                    c11_szc <= c10_szp; end if;
            c12_szc <= c11_szc;
            c13_szc <= c12_szc; c14_szc <= c13_szc;
            c14b_szc <= c14_szc; c14b_sq <= c14_sq;
            c10_px <= c9_px; c10_py <= c9_py;
            c11_px <= c10_px; c11_py <= c10_py;
            c11_sw <= c10_sw; c11_hi <= c10_hi;
            c13_pr <= c12_pr; c14_pr <= c13_pr; c14b_pr <= c14_pr;
            c15_pr <= c14b_pr;
            c14b_cq <= c14_cq; c15_lit <= c14b_cq;
            c16_lit <= c15_lit; c17_lit <= c16_lit;
        end if;
    end process p_chip;

    ------------------------------------------------------------------------
    -- cell-luma buffers: one 8-bit sample per cell column, taken at the top
    -- line of each cell row and read back through the whole of the NEXT one.
    -- Holding it steady is what stops a chip appearing or growing part-way
    -- down its own body as the video under it changes.
    ------------------------------------------------------------------------
    p_cellbuf : process(clk)
        variable v_l    : unsigned(14 downto 0);
        variable v_sum  : unsigned(14 downto 0);
        variable v_avg  : unsigned(7 downto 0);
        variable v_wrf  : boolean;
    begin
        if rising_edge(clk) then
            -- read where the cell row is already known (stage 5): the bank
            -- this row READS is never the one it WRITES, so no collision
            cb0_q <= cbuf0(to_integer(c5_cellx(7 downto 0)));
            cb1_q <= cbuf1(to_integer(c5_cellx(7 downto 0)));

            -- Running sum of the luma across the WHOLE width of the cell.
            -- The sample used to be a single pixel, which carried the source's
            -- full noise straight into a hard presence compare -- so any cell
            -- whose hash sat on the threshold toggled at frame rate.  An
            -- 8..128 pixel average drops that noise by 3-11x.
            v_l := resize(unsigned(s_y_sr(4)(9 downto 2)), 15);
            if c5_nx = 0 then v_sum := v_l;
            else              v_sum := cacc + v_l; end if;
            cacc <= v_sum;
            case s_scl is                       -- divide by the cell width
                when 0      => v_avg := v_sum(10 downto 3);
                when 1      => v_avg := v_sum(11 downto 4);
                when 2      => v_avg := v_sum(12 downto 5);
                when 3      => v_avg := v_sum(13 downto 6);
                when others => v_avg := v_sum(14 downto 7);
            end case;

            -- On an INTERLACED source the two fields sample different physical
            -- lines, so refreshing every field made the threshold alternate at
            -- 30 Hz.  Writing on one field only leaves the other field reading
            -- exactly the values the first one stored, so both fields of a
            -- frame render identically.
            v_wrf := (s_ilace = '0') or (data_in.field_n = '0');
            if c5_top = '1' and c5_nx(5 downto 3) = "111" and v_wrf then
                if c5_celly(0) = '0' then
                    cbuf0(to_integer(c5_cellx(7 downto 0))) <= std_logic_vector(v_avg);
                else
                    cbuf1(to_integer(c5_cellx(7 downto 0))) <= std_logic_vector(v_avg);
                end if;
            end if;

        end if;
    end process p_cellbuf;


    ------------------------------------------------------------------------
    -- DOUGH: bake ramp from the video luma, hash grain, and a relief emboss
    -- driven by the video's own gradient, so the cookie surface is sculpted
    -- by the picture rather than merely tinted by it.
    ------------------------------------------------------------------------
    p_dough : process(clk)
        variable v_e   : signed(9 downto 0);
        variable v_bs  : unsigned(10 downto 0);
        variable v_g   : signed(5 downto 0);
        variable v_n   : signed(5 downto 0);
        variable v_du, v_dv : signed(11 downto 0);
        variable v_sfc : signed(11 downto 0);
        variable v_y   : signed(12 downto 0);
        variable v_ab  : signed(8 downto 0);
    begin
        if rising_edge(clk) then
            -- previous line's luma.  The write trails the read by one pixel:
            -- reading and writing the SAME address in one cycle returns
            -- undefined data on iCE40 EBR (GHDL hides it), so pixel k is
            -- written a clock later, at address k while k+1 is being read.
            if data_in.avid = '1' then
                lb_q <= lram(to_integer(s_xcnt(10 downto 0)));
            end if;
            if s_avid_q = '1' then
                lram(to_integer(s_xcnt_q(10 downto 0))) <= std_logic_vector(d1_y0);
            end if;
            s_xcnt_q <= s_xcnt;
            d1_y0 <= unsigned(data_in.y(9 downto 2));
            d1_y1 <= d1_y0;

            d2_gx <= signed('0' & d1_y0) - signed('0' & d1_y1);
            d2_gy <= signed('0' & d1_y0) - signed('0' & unsigned(lb_q));

            v_e := resize(d2_gx, 10) + resize(d2_gy, 10);
            if    v_e >  80 then d3_emb <= to_signed(80, 8);
            elsif v_e < -80 then d3_emb <= to_signed(-80, 8);
            else                 d3_emb <= resize(v_e, 8); end if;
            v_ab := abs(d2_gx);                            -- |g| <= 255
            d3_ax <= unsigned(v_ab(7 downto 0));
            v_ab := abs(d2_gy);
            d3_ay <= unsigned(v_ab(7 downto 0));

            -- pre-shift by Relief HERE, not where it meets the dough tone
            d4_embs <= shift_left(resize(d3_emb, 10), s_rel);
            emb_sr(0) <= d4_embs;

            -- S10 CRACKS: wherever the picture has a hard edge the crust
            -- splits -- a dark crack, with a lit lip on its far wall (the one
            -- facing the upper-left light).  Folded into the emboss stream,
            -- so it costs no extra delay line and no extra dough add.
            d4_mag <= ('0' & d3_ax) + ('0' & d3_ay);
            if s_crack = '1' and d4_mag > s_ckt then d5_crk <= '1';
            else                                     d5_crk <= '0'; end if;
            d6_crk <= d5_crk;
            if d5_crk = '1' then
                emb_sr(1) <= -s_cdep;
            elsif d6_crk = '1' then
                emb_sr(1) <= emb_sr(0) + s_lip;
            else
                emb_sr(1) <= emb_sr(0);
            end if;
            for i in 2 to 13 loop
                emb_sr(i) <= emb_sr(i - 1);
            end loop;

            -- surface noise, from the live counters (a fixed function of x,y;
            -- it is never compared against anything, so its phase is free).
            -- Both grain multiplies and the pore test finish here, 14 stages
            -- before the dough adder that consumes them -- putting them in
            -- that adder's cone was what held HD at 57 MHz.
            -- the block shift is REGISTERED before the hash: barrel-shifting
            -- straight into f_pack put s_scl -> shift -> hash in one cone and
            -- held HD at 72 MHz.  The noise field is free-running, so the
            -- extra cycle costs nothing.
            nz_xs <= shift_right(s_xcnt, s_ms);
            nz_ys <= shift_right(s_lcnt, s_ms);
            nz_a1 <= f_mix1(f_pack(s_xcnt, s_lcnt, x"1234"));
            nz_b1 <= f_mix1(f_pack(nz_xs, nz_ys, x"77A1"));
            nz_a2 <= f_mix2(nz_a1);
            nz_b2 <= f_mix2(nz_b1);

            v_g := signed(resize(s_grain, 6));
            v_n := signed(resize(nz_a2(3 downto 0), 6)) - 8;
            nz_g1 <= resize(shift_right(v_n * v_g, 1), 9);        -- fine grain
            v_n := signed(resize(nz_b2(7 downto 4), 6)) - 8;
            nz_g2 <= resize(shift_right(v_n * v_g, 2), 9);        -- browning
            if nz_a2(15 downto 12) < s_grain then nz_pore <= '1';
            else                                  nz_pore <= '0'; end if;
            -- chocolate is not a flat fill either
            nz_tex <= resize((signed(resize(nz_a2(8 downto 6), 5)) - 4) & '0', 6)
                      + resize(signed(resize(nz_b2(11 downto 9), 5)) - 4, 6);

            if nz_pore = '1' then
                nz_o <= nz_g1 + nz_g2 - 60;
            else
                nz_o <= nz_g1 + nz_g2;
            end if;

            -- 17: bake ramp multiply
            d17_prd <= unsigned(s_y_sr(16)(9 downto 2)) * s_bspan;

            -- 18: dough tone base, and the two surface offsets (with and
            -- without a cast shadow) so stage 19 is one add and a clamp
            v_bs := ('0' & s_blo) + ('0' & d17_prd(17 downto 8));
            if v_bs > 1023 then d18_base <= to_unsigned(1023, 10);
            else                d18_base <= v_bs(9 downto 0); end if;
            d18_sfc0 <= resize(nz_o, 12) + resize(emb_sr(13), 12);
            d18_sfc1 <= resize(nz_o, 12) + resize(emb_sr(13), 12)
                        - signed('0' & resize(s_shad, 11));

            -- 19: dough tone
            if c18_shadow = '1' then v_sfc := d18_sfc1;
            else                     v_sfc := d18_sfc0; end if;
            v_y := signed(resize(d18_base, 13)) + resize(v_sfc, 13);
            c19_dy <= f_cu10(v_y);

            -- dough chroma follows its own tone: paler dough is more yellow,
            -- darker dough redder.  S8 lets the video's chroma bleed in.
            if s_tint = '1' then
                v_du := shift_right(signed(resize(unsigned(s_u_sr(17)), 12))
                                    - 512, 1);
                v_dv := shift_right(signed(resize(unsigned(s_v_sr(17)), 12))
                                    - 512, 1);
            else
                v_du := (others => '0');
                v_dv := (others => '0');
            end if;
            if    d18_base < 256 then
                c19_du <= f_cu10(to_signed(396, 12) + v_du);
                c19_dv <= f_cu10(to_signed(628, 12) + v_dv);
            elsif d18_base < 512 then
                c19_du <= f_cu10(to_signed(392, 12) + v_du);
                c19_dv <= f_cu10(to_signed(618, 12) + v_dv);
            elsif d18_base < 768 then
                c19_du <= f_cu10(to_signed(388, 12) + v_du);
                c19_dv <= f_cu10(to_signed(606, 12) + v_dv);
            else
                c19_du <= f_cu10(to_signed(396, 12) + v_du);
                c19_dv <= f_cu10(to_signed(590, 12) + v_dv);
            end if;
        end if;
    end process p_dough;

    ------------------------------------------------------------------------
    -- CHIP COLOUR + COMPOSITE
    ------------------------------------------------------------------------
    p_compose : process(clk)
        variable v_base : signed(12 downto 0);
        variable v_tu, v_tv : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            ------------------------------------------------------------
            -- 18: chip base luma, pre-biased with its grain so stage 19
            --     is a single add (see the pulp critical-path lesson).
            --     Chocolate chroma is a constant pair, carried as one flag.
            ------------------------------------------------------------
            if c17_white = '1' and s_wchip = '1' then
                v_base := to_signed(860, 13);                 -- white chocolate
                c18_wh <= '1';
            else
                v_base := signed(resize(c17_tone, 13));       -- dark / milk
                c18_wh <= '0';
            end if;
            c18_basetex <= v_base + resize(nz_tex, 13);

            ------------------------------------------------------------
            -- 19: the chip's final luma
            ------------------------------------------------------------
            c19_cy <= f_cu10(c18_basetex + resize(c18_shade, 13));
            c19_wh <= c18_wh;

            ------------------------------------------------------------
            -- 20: alignment slot (it held the v0.2.0 drop-layer select;
            --     kept so the latency stays 23)
            ------------------------------------------------------------
            c20_ty <= c19_cy; c20_twh <= c19_wh;
            c20_alpha <= c19_alpha;
            c20_dy <= c19_dy; c20_du <= c19_du; c20_dv <= c19_dv;

            ------------------------------------------------------------
            -- 21: luma blend (alpha 0..4, a shift-add); chroma in 3 steps,
            --     which is all an anti-aliased edge needs
            ------------------------------------------------------------
            c21_my <= f_ascale(c20_alpha, c20_dy, c20_ty);
            c21_dy <= c20_dy;
            if c20_twh = '1' then
                v_tu := to_unsigned(424, 10); v_tv := to_unsigned(556, 10);
            else
                v_tu := to_unsigned(470, 10); v_tv := to_unsigned(566, 10);
            end if;
            case c20_alpha is
                when "000" | "001" =>
                    c21_u <= c20_du; c21_v <= c20_dv;
                when "010" =>
                    c21_u <= resize(shift_right(resize(c20_du, 11) + v_tu, 1), 10);
                    c21_v <= resize(shift_right(resize(c20_dv, 11) + v_tv, 1), 10);
                when others =>
                    c21_u <= v_tu; c21_v <= v_tv;
            end case;

            ------------------------------------------------------------
            -- 22: composite, then the blanking gate.  The output is computed
            -- from data_in, so outside active video it MUST be neutral -- a
            -- cookie colour in the blanking corrupts the encoder's colour
            -- reference and no sim can see it.
            ------------------------------------------------------------
            if s_avid_sr(C_LATENCY - 2) = '0' then
                c22_y <= to_unsigned(64, 10);
                c22_u <= to_unsigned(512, 10);
                c22_v <= to_unsigned(512, 10);
            else
                c22_y <= f_cu10(signed(resize(c21_dy, 13))
                                + resize(shift_right(c21_my, 2), 13));
                c22_u <= c21_u;
                c22_v <= c21_v;
            end if;
        end if;
    end process p_compose;

    ------------------------------------------------------------------------
    -- video delay (with the hardware U/V swap into the internal convention)
    ------------------------------------------------------------------------
    p_delay : process(clk)
    begin
        if rising_edge(clk) then
            s_y_sr(0) <= data_in.y;
            s_u_sr(0) <= data_in.v;                -- HW v carries Cb
            s_v_sr(0) <= data_in.u;                -- HW u carries Cr
            for i in 1 to 18 loop
                s_y_sr(i) <= s_y_sr(i - 1);
                s_u_sr(i) <= s_u_sr(i - 1);
                s_v_sr(i) <= s_v_sr(i - 1);
            end loop;
        end if;
    end process p_delay;

    ------------------------------------------------------------------------
    -- sync delay + output
    ------------------------------------------------------------------------
    p_sync : process(clk)
    begin
        if rising_edge(clk) then
            s_avid_sr    <= data_in.avid    & s_avid_sr   (0 to C_LATENCY - 2);
            s_hsync_n_sr <= data_in.hsync_n & s_hsync_n_sr(0 to C_LATENCY - 2);
            s_vsync_n_sr <= data_in.vsync_n & s_vsync_n_sr(0 to C_LATENCY - 2);
            s_field_n_sr <= data_in.field_n & s_field_n_sr(0 to C_LATENCY - 2);
        end if;
    end process p_sync;

    s_io_align_in.y       <= std_logic_vector(c22_y);
    s_io_align_in.u       <= std_logic_vector(c22_v);   -- swap back out to HW
    s_io_align_in.v       <= std_logic_vector(c22_u);
    s_io_align_in.avid    <= s_avid_sr(C_LATENCY - 1);
    s_io_align_in.hsync_n <= s_hsync_n_sr(C_LATENCY - 1);
    s_io_align_in.vsync_n <= s_vsync_n_sr(C_LATENCY - 1);
    s_io_align_in.field_n <= s_field_n_sr(C_LATENCY - 1);

    -- IO-align pad: video and syncs delayed together, so only the total
    -- latency changes (23 -> 24).
    p_io_align_pad : process(clk)
    begin
        if rising_edge(clk) then
            s_io_align_pad(0) <= s_io_align_in;
        end if;
    end process p_io_align_pad;

    data_out <= s_io_align_pad(0);

end architecture morsel;
