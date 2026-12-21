-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Bishop II (v0.1.0, 2026-12-20).  A wireframe head, started over: 391 vertices and 809 edges (Bishop has 138 and
-- 256), turned in true 3D with perspective, with a skull, a neck, eyes that look about, lids that blink, a jaw that
-- talks and five expressions.  Only the half the head needs is stored (232 vertices, 470 edges); the other half is
-- its mirror image.
--
--   [C] ENGINE     once a field: a 24-bit microcoded machine (Oracle's, with one register-file copy): the controls,
--                  the head's life (blink, glances, speech, sway), the morphs blended into the 62 moved vertices,
--                  the turn-and-project matrix, the four colours.  About 20,000 clocks.
--   [D] TRANSFORM  hardwired, over the field's last lines (once the finder is done with the old vertices): every
--                  stored vertex through four matrix rows (screen x, screen y, depth, facing), its mirror image
--                  from the same products, perspective, the screen centre, into the projected-vertex RAM.
--                  55 clocks a vertex, 12,760 in all; the vblank is left for the first band's search.
--   [E] FINDER     per 8-row band, one band ahead of the walker: goes through the stored edges and their mirror
--                  images, reads both ends, and for each edge that starts in the band works out its level (which
--                  way its ends face), its slope (a serial divide) and appends a 48-bit record to the active table.
--   [F] WALKER     per line, for the next row: each active record steps its x; its run is stamped into the idle bank
--                  of the line buffer 8 pixels a clock (2-bit levels, the highest wins) and, for a fill outline,
--                  one toggle bit.  Lines are 1 .. 3 px wide: the run reaches back over the last rows.
--   [G] PIXEL      the line buffer read and cleared behind the beam, fill parity, four colours, output conditioning.
--
-- The field a viewer sees was computed by the engine during the field before.  The model of all of it, bit for bit,
-- is in gen/ (b2prog.py the microprogram, b2model.py the hardwired parts); bishop2_pkg.vhd comes from gen_pkg.py
-- there.  SUMMARY.md has the controls, the numbers and the known limits.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.bishop2_pkg.all;
use work.all;

architecture bishop2 of program_top is
    constant C_LAT : integer := 12;   -- = processing_delay_clks
    constant C_AV  : integer := 6;    -- generated avid (6 after the source's) + 6

    attribute no_rw_check : boolean;
    attribute ram_style : string;

    -- the stroke box by timing class: rows a line reaches back, pixels added left and right
    type t_u2x8 is array (0 to 7) of unsigned(1 downto 0);
    function f_tab(k : integer) return t_u2x8 is
        variable r : t_u2x8;
        variable l : integer;
    begin
        for i in 0 to 7 loop
            l := (C_WX(i) - 1) / 2;
            case k is
                when 0      => r(i) := to_unsigned(C_WY(i) - 1, 2);
                when 1      => r(i) := to_unsigned(l, 2);
                when others => r(i) := to_unsigned(C_WX(i) - 1 - l, 2);
            end case;
        end loop;
        return r;
    end function;
    constant C_SP : t_u2x8 := f_tab(0);
    constant C_SL : t_u2x8 := f_tab(1);
    constant C_SR : t_u2x8 := f_tab(2);

    -- ==== [A] timing ====
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_cls  : integer range 0 to 7 := 0;
    signal s_p    : unsigned(1 downto 0) := "10";
    signal s_phl  : signed(13 downto 0) := to_signed(1, 14);
    signal s_phr, s_phrm : signed(13 downto 0) := (others => '0');
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_avq, s_avr : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);
    signal s_row  : unsigned(10 downto 0) := (others => '0');
    signal s_rows : unsigned(10 downto 0) := to_unsigned(1080, 11);
    signal s_bmax : unsigned(8 downto 0) := to_unsigned(135, 9);    -- bands in a field
    signal f_flags : std_logic_vector(4 downto 0) := (others => '0');   -- glass, facets, fill of loop 1 / 2 / 3
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(4 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_start : std_logic := '0';
    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_hsync_sr, s_vsync_sr : t_bit_shift := (others => '1');
    signal av : std_logic_vector(0 to C_LAT) := (others => '0');

    -- ==== [B] camera: left - right, top - bottom and total light (about 100,000 samples a field at every timing) ====
    signal cm_x, cm_y, cm_s : signed(21 downto 0) := (others => '0');
    signal cl_x, cl_y, cl_s : signed(17 downto 0) := (others => '0');
    signal cm_xm  : unsigned(2 downto 0) := "111";
    signal cm_ym  : std_logic := '1';

    -- ==== [C] engine ====
    type t_rf16 is array (0 to 255) of std_logic_vector(15 downto 0);
    type t_rf8  is array (0 to 255) of std_logic_vector(7 downto 0);
    function rf_lo(c : t_c_rfinit) return t_rf16 is
        variable r : t_rf16;
    begin
        for i in 0 to 255 loop r(i) := c(i)(15 downto 0); end loop;
        return r;
    end function;
    function rf_hi(c : t_c_rfinit) return t_rf8 is
        variable r : t_rf8;
    begin
        for i in 0 to 255 loop r(i) := c(i)(23 downto 16); end loop;
        return r;
    end function;
    signal rf_l : t_rf16 := rf_lo(C_RFINIT);
    signal rf_h : t_rf8  := rf_hi(C_RFINIT);
    attribute ram_style of rf_l : signal is "block";
    attribute ram_style of rf_h : signal is "block";
    attribute no_rw_check of rf_l : signal is true;
    attribute no_rw_check of rf_h : signal is true;
    signal rf_ra  : unsigned(7 downto 0);
    signal rf_ql  : std_logic_vector(15 downto 0) := (others => '0');
    signal rf_qh  : std_logic_vector(7 downto 0) := (others => '0');
    signal rf_q   : std_logic_vector(23 downto 0);
    signal u_pc   : unsigned(8 downto 0) := (others => '0');
    signal u_st   : unsigned(2 downto 0) := (others => '0');   -- 0 fetch 1 decode 2 operand A 3 operand B 4 execute
    signal u_gwt  : unsigned(2 downto 0) := (others => '0');
    signal u_ir   : std_logic_vector(31 downto 0) := (others => '0');
    signal u_rom  : std_logic_vector(31 downto 0) := (others => '0');
    signal u_fa   : unsigned(8 downto 0);
    signal u_wlast, u_we, u_owe : std_logic := '0';
    signal u_wa   : unsigned(7 downto 0) := (others => '0');
    signal u_wd   : std_logic_vector(23 downto 0) := (others => '0');
    signal u_ctlv, u_ctlr : signed(23 downto 0) := (others => '0');
    signal u_sh, u_b : signed(23 downto 0) := (others => '0');
    signal u_shc  : unsigned(3 downto 0) := (others => '0');
    signal u_rsel : unsigned(2 downto 0) := (others => '0');
    signal u_rwr, u_cin, u_ismin, u_bltr : std_logic := '0';
    signal u_romr : signed(12 downto 0) := (others => '0');
    signal u_go   : std_logic := '0';
    signal u_park : std_logic := '1';
    signal u_hold : std_logic := '1';      -- held at word 0 until the first transform has run
    -- engine ROM ports
    signal qs_ang : unsigned(9 downto 0) := (others => '0');
    signal qs_q   : std_logic_vector(11 downto 0) := (others => '0');
    signal qs_d   : unsigned(11 downto 0) := (others => '0');
    signal qs_n1, qs_n2 : std_logic := '0';
    signal mo_a   : unsigned(8 downto 0) := (others => '0');
    signal mo_q   : std_logic_vector(15 downto 0) := (others => '0');
    signal mo_d   : std_logic_vector(15 downto 0) := (others => '0');
    signal bs_a, bs_ea : unsigned(7 downto 0) := (others => '0');
    signal bs_q   : std_logic_vector(31 downto 0) := (others => '0');
    signal bs_d   : std_logic_vector(31 downto 0) := (others => '0');
    -- output ports: the four colours (ground, dim, mid, bright / fill: Y 8, U 6, V 6), flags, the screen centre
    type t_col is array (0 to 3) of std_logic_vector(19 downto 0);
    signal c_col  : t_col := (others => x"10820");
    signal o_flags : std_logic_vector(4 downto 0) := (others => '0');
    signal o_cx, o_cy : signed(13 downto 0) := (others => '0');

    -- ==== multiplier: signed 12 x 12, a nibble of the second operand a clock (one 12 x 5 product and one adder) ====
    signal m_eng, xf_mld : std_logic := '0';
    signal m_a, xf_ma, xf_mb : signed(11 downto 0) := (others => '0');
    signal m_bs   : std_logic_vector(11 downto 0) := (others => '0');
    signal m_k, m_ppk : unsigned(1 downto 0) := "11";
    signal m_pp   : signed(16 downto 0) := (others => '0');
    signal m_acc  : signed(24 downto 0) := (others => '0');
    signal m_rdy  : std_logic := '0';
    signal m_p    : signed(23 downto 0);

    -- ==== [D] transform ====
    signal xf_run, xf_rdy, z_pend, f_go, sr_cur, xf_wdt : std_logic := '0';
    signal xf_want : std_logic := '1';
    signal xf_wd  : unsigned(1 downto 0) := (others => '0');
    signal xf_i   : unsigned(7 downto 0) := (others => '0');
    signal xf_ph, xf_r3 : unsigned(1 downto 0) := (others => '0');   -- clock of a slot, slot of a row
    signal xf_row : unsigned(2 downto 0) := (others => '0');
    signal xf_rp  : unsigned(3 downto 0) := (others => '0');
    signal xf_rfa : unsigned(7 downto 0);
    signal xv_x, xv_y, xv_z : signed(11 downto 0) := (others => '0');
    signal xv_c   : unsigned(1 downto 0) := (others => '0');
    signal xa_a, xa_b, xa_c : signed(23 downto 0) := (others => '0');
    signal xr0, xr1, xr0m, xr1m : signed(13 downto 0) := (others => '0');
    signal xrw, xrwm : signed(11 downto 0) := (others => '0');
    signal xf_f, xf_fm : unsigned(1 downto 0) := (others => '0');
    -- projected vertices: x 11.2 [25:13], y 11 [12:2], facing [1:0]; index 256 + i is the mirror image of i
    type t_sr is array (0 to 511) of std_logic_vector(31 downto 0);
    signal sr_ram : t_sr := (others => (others => '0'));
    attribute ram_style of sr_ram : signal is "block";
    attribute no_rw_check of sr_ram : signal is true;
    signal sr_we  : std_logic := '0';
    signal sr_wa  : unsigned(8 downto 0) := (others => '0');
    signal sr_ra  : unsigned(8 downto 0);
    signal sr_wd  : std_logic_vector(31 downto 0) := (others => '0');
    signal sr_q   : std_logic_vector(31 downto 0) := (others => '0');

    -- ==== [E] finder ====
    signal tp_q   : std_logic_vector(23 downto 0) := (others => '0');
    signal sc_st  : integer range 0 to 13 := 0;
    signal sc_nb  : unsigned(8 downto 0) := (others => '0');      -- bands searched this field
    signal sc_band : unsigned(7 downto 0) := (others => '0');
    signal sc_e   : unsigned(8 downto 0) := (others => '0');
    signal sc_a, sc_b : unsigned(8 downto 0) := (others => '0');
    signal sc_mf, sc_fin, sc_end, sc_ret2 : std_logic := '0';
    signal sc_grp, sc_fid : unsigned(1 downto 0) := (others => '0');
    signal sc_va, sc_vb : std_logic_vector(25 downto 0) := (others => '0');
    signal sc_xt, sc_xb : unsigned(12 downto 0) := (others => '0');
    signal sc_yt, sc_yb : unsigned(10 downto 0) := (others => '0');
    signal sc_dy  : unsigned(10 downto 0) := (others => '0');
    signal sc_dx  : signed(13 downto 0) := (others => '0');
    signal sc_adx : unsigned(9 downto 0) := (others => '0');
    signal sc_lvl : unsigned(1 downto 0) := (others => '0');
    signal sc_flr, sc_fl, sc_neg, sc_app : std_logic := '0';
    signal sc_n   : unsigned(7 downto 0) := (others => '0');
    signal dv_n   : unsigned(14 downto 0) := (others => '0');
    signal dv_r   : unsigned(8 downto 0) := (others => '0');
    signal dv_d   : unsigned(7 downto 0) := to_unsigned(1, 8);
    signal dv_cnt : unsigned(3 downto 0) := (others => '0');
    signal dv_bsy : std_logic := '0';
    signal sc_rec : std_logic_vector(47 downto 0);
    signal ap_ok, sc_all : std_logic;

    -- ==== active table: [47] waiting, [46:43] rows to wait / {k, t}, [42:41] level, [40] fill toggle,
    --      [39:32] rows left, [31] slope sign, [30:17] slope 8.6, [16:0] x 11.6 ====
    type t_ac is array (0 to 255) of std_logic_vector(15 downto 0);
    signal ac0, ac1, ac2 : t_ac := (others => (others => '0'));
    attribute ram_style of ac0 : signal is "block";
    attribute ram_style of ac1 : signal is "block";
    attribute ram_style of ac2 : signal is "block";
    attribute no_rw_check of ac0 : signal is true;
    attribute no_rw_check of ac1 : signal is true;
    attribute no_rw_check of ac2 : signal is true;
    signal ac_q   : std_logic_vector(47 downto 0) := (others => '0');
    signal ac_we  : std_logic := '0';
    signal aw_we  : std_logic;
    signal ac_wd  : std_logic_vector(47 downto 0) := (others => '0');
    signal aw_d   : std_logic_vector(47 downto 0);
    signal ac_wa  : unsigned(7 downto 0) := (others => '0');
    signal aw_a   : unsigned(7 downto 0);
    signal act_n  : unsigned(7 downto 0) := (others => '0');

    -- ==== [F] walker and stamper ====
    signal wk_st  : integer range 0 to 7 := 0;
    signal wk_nxt : unsigned(10 downto 0) := (others => '0');     -- the next row to walk
    signal wk_i, wk_j, wk_end : unsigned(7 downto 0) := (others => '0');
    signal wk_can, wk_blind, wk_cp, wk_apd, ln_new : std_logic := '0';
    signal e_w, e_fl, e_sg, e_cp : std_logic := '0';
    signal e_q    : unsigned(3 downto 0) := (others => '0');
    signal e_lvl  : unsigned(1 downto 0) := (others => '0');
    signal e_n    : unsigned(7 downto 0) := (others => '0');
    signal e_m    : unsigned(13 downto 0) := (others => '0');
    signal e_x    : unsigned(16 downto 0) := (others => '0');
    signal c_xh, c_xt : signed(18 downto 0) := (others => '0');
    signal c_ks   : unsigned(15 downto 0) := (others => '0');
    signal c_pos, c_neg, c_stamp, c_fill, c_alive, st_on : std_logic := '0';
    signal c_xf   : unsigned(10 downto 0) := (others => '0');
    signal c_rec  : std_logic_vector(47 downto 0) := (others => '0');
    signal r_lo, r_hi : signed(13 downto 0) := (others => '0');
    signal s_wm1  : signed(13 downto 0) := to_signed(1919, 14);
    signal st_lo, st_hi : unsigned(10 downto 0) := (others => '0');
    signal st_cur : unsigned(7 downto 0) := (others => '0');
    signal st_first : std_logic := '0';
    signal p1_v, p1_first, p1_last, p1f_v : std_logic := '0';
    signal p1_a   : unsigned(7 downto 0) := (others => '0');
    signal p1f_a  : unsigned(6 downto 0) := (others => '0');
    signal p1f_b  : unsigned(3 downto 0) := (others => '0');
    signal lw_we, fw_we : std_logic := '0';
    signal lw_a   : unsigned(7 downto 0) := (others => '0');
    signal fw_a   : unsigned(6 downto 0) := (others => '0');
    signal lw_d, fw_d : std_logic_vector(15 downto 0) := (others => '0');
    -- line buffer (8 pixels of 2 bits a word) and fill plane (16 toggle bits a word), a RAM per bank.  Bank A holds
    -- the even rows.  s_row(0) says whose turn it is: the walker builds in A while it is '0', the beam shows B.
    signal lba, lbb, fba, fbb : t_ac := (others => (others => '0'));
    attribute ram_style of lba : signal is "block";
    attribute ram_style of lbb : signal is "block";
    attribute ram_style of fba : signal is "block";
    attribute ram_style of fbb : signal is "block";
    attribute no_rw_check of lba : signal is true;
    attribute no_rw_check of lbb : signal is true;
    attribute no_rw_check of fba : signal is true;
    attribute no_rw_check of fbb : signal is true;
    signal lba_q, lbb_q, fba_q, fbb_q : std_logic_vector(15 downto 0) := (others => '0');
    signal lba_ra, lbb_ra, lba_wa, lbb_wa, fba_ra, fbb_ra, fba_wa, fbb_wa : unsigned(7 downto 0);
    signal lba_we, lbb_we, fba_we, fbb_we : std_logic;
    signal lba_wd, lbb_wd, fba_wd, fbb_wd : std_logic_vector(15 downto 0);
    signal cl_run : std_logic := '0';
    signal cl_a   : unsigned(7 downto 0) := (others => '0');

    -- ==== [G] pixel path ====
    signal dx0    : unsigned(10 downto 0) := (others => '0');
    signal dp_cwe, dp_fwe, dp_par : std_logic := '0';
    signal dp_cwa, dp_fwa : unsigned(7 downto 0) := (others => '0');
    signal lsh, fsh : std_logic_vector(15 downto 0) := (others => '0');
    signal s_y3 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u3, s_v3 : unsigned(9 downto 0) := to_unsigned(512, 10);
    type t_u10x3 is array (0 to 2) of unsigned(9 downto 0);
    signal s_d1, s_d2 : t_u10x3 := (to_unsigned(64, 10), to_unsigned(512, 10), to_unsigned(512, 10));
    signal s_y5, s_y6 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u5, s_v5, s_u6, s_v6 : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- the mirror image of a vertex: the other half's copy, for the ones that have one
    function f_mir1(i : unsigned(8 downto 0)) return unsigned is
    begin
        if i(7 downto 0) >= C_P0 then return (not i(8)) & i(7 downto 0);
        else return i;
        end if;
    end function;
    -- how squarely a vertex faces the viewer: 0 away, 1 edge-on, 2, 3 square on
    function f_cls(v : signed(23 downto 0)) return unsigned is
    begin
        if v(23) = '1' then return "00";
        elsif unsigned(v(22 downto 10)) >= C_T2 then return "11";
        elsif v(22 downto 14) /= "000000000" then return "10";
        else return "01";
        end if;
    end function;
begin

    ---------------------------------------------------------------------------
    -- [A] timing: the vblank zone (no active video for 1024 clocks), measured width and rows
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_t : integer range 0 to 15;
        variable v_c : integer range 0 to 7;
        variable v_b : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            v_t := to_integer(unsigned(s_tid));
            v_c := C_TCLASS(v_t);
            s_cls  <= v_c;
            s_p    <= C_SP(v_c);
            s_phl  <= signed(resize(C_SL(v_c), 14));
            s_phr  <= signed(resize(C_SR(v_c), 14));
            s_phrm <= signed(resize(C_SR(v_c), 14)) - 1;
            case v_c is
                when 0 | 1  => cm_xm <= "111";
                when 2      => cm_xm <= "011";
                when others => cm_xm <= "001";
            end case;
            case v_c is
                when 1 | 3 | 4 => cm_ym <= '0';
                when others    => cm_ym <= '1';
            end case;

            if data_in.avid = '1' then
                s_idle <= (others => '0');
            elsif s_idle /= 1023 then
                s_idle <= s_idle + 1;
            end if;
            if s_idle = 1023 then s_zone <= '1'; else s_zone <= '0'; end if;
            s_zone_d <= s_zone;
            s_zgo <= s_zone and not s_zone_d;

            s_avq <= data_in.avid;
            s_avr <= data_in.avid and not s_avq;
            if data_in.avid = '1' then
                s_hcnt <= s_hcnt + 1;
            elsif s_avq = '1' then
                if s_hcnt > s_wmax then s_wmax <= s_hcnt; end if;
                s_hcnt <= (others => '0');
            end if;
            if s_zgo = '1' then
                s_rows <= s_row;
                s_row <= (others => '0');
            elsif s_avr = '1' and s_row /= 2047 then
                s_row <= s_row + 1;
            end if;
            if s_zgo = '1' then
                s_w <= s_wmax; s_wmax <= (others => '0');
            end if;
            if f_go = '1' then f_flags <= o_flags; end if;
            s_wm1  <= signed(resize(s_w, 14)) - 1;
            v_b    := resize(s_rows, 12) + 7;
            s_bmax <= v_b(11 downto 3);

            s_hsync_sr(0) <= data_in.hsync_n; s_vsync_sr(0) <= data_in.vsync_n;
            for i in 1 to C_LAT - 1 loop
                s_hsync_sr(i) <= s_hsync_sr(i - 1); s_vsync_sr(i) <= s_vsync_sr(i - 1);
            end loop;
            av(1 to C_LAT) <= av(0 to C_LAT - 1);
        end if;
    end process p_ctrl;
    av(0) <= g_avid;

    -- generated avid (parity-locked: 6 clocks after the source's first sample, 7 on a line of the other parity)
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
    -- [B] camera: three sums a field, up to 121,500 after the shift (the engine scales them to the light)
    ---------------------------------------------------------------------------
    p_cam : process(clk)
        variable v_s : signed(21 downto 0);
    begin
        if rising_edge(clk) then
            v_s := signed(resize(unsigned(data_in.y(9 downto 6)), 22));
            if s_zgo = '1' then
                cl_x <= cm_x(21 downto 4); cl_y <= cm_y(21 downto 4); cl_s <= cm_s(21 downto 4);
                cm_x <= (others => '0'); cm_y <= (others => '0'); cm_s <= (others => '0');
            elsif data_in.avid = '1' and (s_hcnt(2 downto 0) and cm_xm) = "000" and (s_row(0) and cm_ym) = '0' then
                cm_s <= cm_s + v_s;
                if s_hcnt < ('0' & s_w(11 downto 1)) then cm_x <= cm_x + v_s; else cm_x <= cm_x - v_s; end if;
                if s_row < ('0' & s_rows(10 downto 1)) then cm_y <= cm_y + v_s; else cm_y <= cm_y - v_s; end if;
            end if;
        end if;
    end process p_cam;

    ---------------------------------------------------------------------------
    -- [C] engine.  Held at word 0 from configuration until the first field begins (its tables start the head
    -- unseen), then one pass a field: it parks at WAIT, the transform takes the register file near the end of the
    -- field, and the next field's beginning is the go.  If three fields pass without a field beginning (the
    -- transform still waiting for the engine), the engine is put back on hold.
    ---------------------------------------------------------------------------
    p_ueng : process(clk)
        variable v_r      : signed(23 downto 0);
        variable v_op     : integer range 0 to 31;
        variable v_op2    : integer range 0 to 31;
        variable v_stl    : boolean;
        variable v_jmp    : boolean;
        variable v_fa     : std_logic_vector(23 downto 0);
        variable v_sum    : signed(24 downto 0);
        variable v_s26    : signed(25 downto 0);
        variable v_blt    : std_logic;
        variable v_bt     : signed(23 downto 0);
    begin
        if rising_edge(clk) then
            u_wlast <= u_we;
            u_we  <= '0';
            u_owe <= '0';
            m_eng <= '0';

            if u_hold = '1' then
                u_st   <= "000";
                u_pc   <= (others => '0');
                u_gwt  <= (others => '0');
                u_go   <= '0';
                u_park <= '1';
                if f_go = '1' then
                    u_hold <= '0';
                    u_park <= '0';
                end if;
            else
                if f_go = '1' then u_go <= '1'; end if;
                case to_integer(u_st) is
                    when 0 =>                      -- fetch (after a jump only)
                        u_st <= "001";
                    when 1 =>                      -- decode: operand A's address goes straight off the ROM output
                        u_ir <= u_rom;
                        u_st <= "010";
                    when 2 =>                      -- operand A (the previous result lands on this read's edge)
                        if u_wlast = '1' and unsigned(u_ir(18 downto 11)) = u_wa then
                            v_fa := u_wd;
                        else
                            v_fa := rf_q;
                        end if;
                        u_sh <= signed(v_fa);
                        u_st <= "011";
                    when 3 =>                      -- operand B; pre-decode
                        v_op2 := to_integer(unsigned(u_ir(31 downto 27)));
                        case v_op2 is
                            when 3 | 15 | 16 | 19 | 20 =>
                                u_b <= signed(not rf_q);  u_cin <= '1';
                            when others =>
                                u_b <= signed(rf_q);      u_cin <= '0';
                        end case;
                        if v_op2 = 15 then u_ismin <= '1'; else u_ismin <= '0'; end if;
                        u_ctlr <= u_ctlv;
                        case v_op2 is
                            when 1 | 4 | 5 | 10 => u_rsel <= "000"; u_rwr <= '1';   -- MOV SHR SHL STX
                            when 2 | 3        => u_rsel <= "001"; u_rwr <= '1';   -- ADD SUB
                            when 6            => u_rsel <= "010"; u_rwr <= '1';   -- AND
                            when 7            => u_rsel <= "011"; u_rwr <= '1';   -- LDI
                            when 9            => u_rsel <= "100"; u_rwr <= '1';   -- MRD
                            when 11 | 14      => u_rsel <= "101"; u_rwr <= '1';   -- SIN LDM
                            when 15 | 16      => u_rsel <= "110"; u_rwr <= '1';   -- MIN MAX
                            when 12           => u_rsel <= "111"; u_rwr <= '1';   -- CTL
                            when others       => u_rsel <= "000"; u_rwr <= '0';
                        end case;
                        u_shc <= unsigned(u_ir(6 downto 3));
                        if v_op2 = 10 then         -- STX: the register operand B names
                            u_wa <= unsigned(rf_q(7 downto 0));
                        else
                            u_wa <= unsigned(u_ir(26 downto 19));
                        end if;
                        u_st  <= "100";
                    when others =>                 -- execute: everything read here is a register
                        v_op  := to_integer(unsigned(u_ir(31 downto 27)));
                        v_stl := false;
                        v_jmp := false;
                        v_s26 := (u_sh(23) & u_sh & '1') + (u_b(23) & u_b & u_cin);
                        v_sum := v_s26(25 downto 1);
                        v_blt := v_sum(24);
                        v_bt  := not u_b;
                        case to_integer(u_rsel) is
                            when 0 => v_r := u_sh;
                            when 1 => v_r := v_sum(23 downto 0);
                            when 2 => v_r := u_sh and u_b;
                            when 3 => v_r := resize(signed(u_ir(18 downto 0)), 24);
                            when 4 =>
                                if u_ir(0) = '1' then v_r := resize(m_p(23 downto 11), 24);
                                else                  v_r := m_p; end if;
                            when 5 => v_r := resize(u_romr, 24);
                            when 6 => if (u_bltr xor u_ismin) = '0' then v_r := u_sh; else v_r := v_bt; end if;
                            when others => v_r := u_ctlr;
                        end case;

                        case v_op is
                            when 4 | 5 =>                  -- SHR / SHL, serial
                                if u_shc /= 0 then
                                    if v_op = 4 then u_sh <= shift_right(u_sh, 1);
                                    else             u_sh <= shift_left(u_sh, 1); end if;
                                    u_shc <= u_shc - 1;
                                    v_stl := true;
                                end if;
                            when 8 =>                      -- MUL
                                m_eng <= '1';
                            when 9 =>                      -- MRD waits for the product
                                if m_rdy = '0' or m_eng = '1' then v_stl := true; end if;
                            when 15 | 16 =>                -- MIN / MAX: compare, then select
                                if u_gwt = 0 then
                                    u_bltr <= v_blt;
                                    u_gwt  <= "001";
                                    v_stl  := true;
                                else
                                    u_gwt <= (others => '0');
                                end if;
                            when 11 | 14 =>                -- ROM reads: 0 address, 1 the RAM, 2 into fabric, 3 the result
                                if u_gwt = 0 then
                                    qs_ang <= unsigned(u_sh(9 downto 0));
                                    mo_a   <= unsigned(u_sh(8 downto 0));
                                    bs_ea  <= unsigned(u_sh(7 downto 0));
                                end if;
                                if u_gwt = 3 then
                                    if v_op = 11 then
                                        if qs_n2 = '1' then u_romr <= -signed(resize(qs_d, 13));
                                        else u_romr <= signed(resize(qs_d, 13)); end if;
                                    else
                                        case u_ir(2 downto 0) is
                                            when "000"  => u_romr <= resize(signed(mo_d(7 downto 0)),13);
                                            when "001"  => u_romr <= resize(signed(mo_d(15 downto 8)),13);
                                            when "010"  => u_romr <= resize(signed(bs_d(9 downto 0)),13);
                                            when "011"  => u_romr <= resize(signed(bs_d(19 downto 10)),13);
                                            when others => u_romr <= resize(signed(bs_d(29 downto 20)),13);
                                        end case;
                                    end if;
                                end if;
                                if u_gwt = 4 then
                                    u_gwt <= (others => '0');
                                else
                                    u_gwt <= u_gwt + 1;
                                    v_stl := true;
                                end if;
                            when 13 =>                     -- OUT: p_ports writes from the operand register
                                u_owe <= '1';
                            when 21 =>                     -- WAIT: parked until the transform is done
                                if u_go = '1' then
                                    u_go   <= '0';
                                    u_park <= '0';
                                else
                                    u_park <= '1';
                                    v_stl  := true;
                                end if;
                            when 17 => v_jmp := true;
                                       u_pc <= unsigned(u_ir(8 downto 0));
                            when 18 => if u_sh /= 0 then
                                           v_jmp := true;
                                           u_pc <= unsigned(u_ir(8 downto 0));
                                       end if;
                            when 19 => if v_blt = '1' then
                                           v_jmp := true;
                                           u_pc <= unsigned(u_ir(24 downto 19)) & unsigned(u_ir(2 downto 0));
                                       end if;
                            when 20 => if v_blt = '0' then
                                           v_jmp := true;
                                           u_pc <= unsigned(u_ir(24 downto 19)) & unsigned(u_ir(2 downto 0));
                                       end if;
                            when 23 => v_jmp := true;
                                       u_pc <= unsigned(u_sh(8 downto 0));
                            when others => null;
                        end case;

                        if v_stl then
                            u_st <= "100";
                        elsif v_jmp then
                            u_st <= "000";
                        else
                            u_st <= "001";
                            u_pc <= u_pc + 1;
                        end if;
                        u_wd <= std_logic_vector(v_r);
                        if u_rwr = '1' and not v_stl then
                            u_we <= '1';
                        end if;
                end case;
            end if;
            if xf_wdt = '1' then u_hold <= '1'; end if;
        end if;
    end process p_ueng;

    with to_integer(unsigned(u_ir(14 downto 11))) select u_ctlv <=
        signed(resize(unsigned(registers_in(0)), 24)) when 0,
        signed(resize(unsigned(registers_in(1)), 24)) when 1,
        signed(resize(unsigned(registers_in(2)), 24)) when 2,
        signed(resize(unsigned(registers_in(3)), 24)) when 3,
        signed(resize(unsigned(registers_in(4)), 24)) when 4,
        signed(resize(unsigned(registers_in(5)), 24)) when 5,
        signed(resize(unsigned(registers_in(6)(4 downto 0)), 24)) when 6,
        signed(resize(unsigned(registers_in(7)), 24)) when 7,
        to_signed(s_cls, 24)                          when 8,
        resize(cl_x, 24)                              when 10,
        resize(cl_y, 24)                              when 11,
        resize(cl_s, 24)                              when 12,
        (others => '0')                               when others;

    u_fa <= u_pc + 1 when u_st = "100" else u_pc;
    p_urom : process(clk)
    begin
        if rising_edge(clk) then
            u_rom <= C_UCODE(to_integer(u_fa));
        end if;
    end process p_urom;

    -- register file: one copy; the transform borrows the read port while the engine is parked
    rf_ra <= xf_rfa when xf_run = '1' else
             unsigned(u_rom(18 downto 11)) when u_st = "001" else
             unsigned(u_ir(10 downto 3));
    p_rf : process(clk)
    begin
        if rising_edge(clk) then
            if u_we = '1' then
                rf_l(to_integer(u_wa)) <= u_wd(15 downto 0);
                rf_h(to_integer(u_wa)) <= u_wd(23 downto 16);
            end if;
            rf_ql <= rf_l(to_integer(rf_ra));
            rf_qh <= rf_h(to_integer(rf_ra));
        end if;
    end process p_rf;
    rf_q <= rf_qh & rf_ql;

    p_qrom : process(clk)
        variable v_i : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            if qs_ang(8) = '1' then v_i := not qs_ang(7 downto 0); else v_i := qs_ang(7 downto 0); end if;
            qs_q  <= C_QSIN(to_integer(v_i));
            qs_n1 <= qs_ang(9);
            qs_d  <= unsigned(qs_q);
            qs_n2 <= qs_n1;
        end if;
    end process p_qrom;
    p_mrom : process(clk) begin if rising_edge(clk) then mo_q <= C_MORPH(to_integer(mo_a)); mo_d <= mo_q; end if; end process;
    bs_a <= xf_i when xf_run = '1' else bs_ea;
    p_brom : process(clk) begin if rising_edge(clk) then bs_q <= C_BASE(to_integer(bs_a)); bs_d <= bs_q; end if; end process;

    p_ports : process(clk)
    begin
        if rising_edge(clk) then
            if u_owe = '1' then
                case u_ir(21 downto 19) is
                    when "000" | "001" | "010" | "011" =>
                        c_col(to_integer(unsigned(u_ir(20 downto 19)))) <= std_logic_vector(u_sh(19 downto 0));
                    when "100"  => o_flags <= std_logic_vector(u_sh(4 downto 0));
                    when "101"  => o_cx <= u_sh(13 downto 0);
                    when "110"  => o_cy <= u_sh(13 downto 0);
                    when others => null;
                end case;
            end if;
        end if;
    end process p_ports;

    ---------------------------------------------------------------------------
    -- the multiplier (the engine's MUL and the transform share it)
    ---------------------------------------------------------------------------
    p_mul : process(clk)
        variable v_n   : signed(4 downto 0);
        variable v_sg  : std_logic;
        variable v_pp8 : signed(24 downto 0);
    begin
        if rising_edge(clk) then
            if m_eng = '1' then
                m_a <= u_sh(11 downto 0); m_bs <= std_logic_vector(u_b(11 downto 0)); m_k <= "00"; m_rdy <= '0';
            elsif xf_mld = '1' then
                m_a <= xf_ma; m_bs <= std_logic_vector(xf_mb); m_k <= "00"; m_rdy <= '0';
            else
                m_bs <= "0000" & m_bs(11 downto 4);
                if m_k /= "11" then m_k <= m_k + 1; end if;
            end if;
            if m_k = "10" then v_sg := m_bs(3); else v_sg := '0'; end if;   -- the top nibble carries the sign
            v_n := signed(v_sg & m_bs(3 downto 0));
            m_pp  <= m_a * v_n;
            m_ppk <= m_k;
            v_pp8 := m_pp & "00000000";
            if m_ppk = "00" then
                m_acc <= v_pp8;
            elsif m_ppk /= "11" then
                m_acc <= shift_right(m_acc, 4) + v_pp8;
                if m_ppk = "10" then m_rdy <= '1'; end if;
            end if;
        end if;
    end process p_mul;
    m_p <= m_acc(23 downto 0);

    ---------------------------------------------------------------------------
    -- [D] transform.  A product takes a 3-clock slot (ph 0 .. 2); three slots (r3) make a row; rows 0 .. 3 are the
    -- matrix rows (screen x, screen y, depth factor, facing), 4 and 5 the perspective and the writes.  The register
    -- file holds the coefficients in read order: m0 c m1 m2 a row; the facing row is the one of the vertex's part
    -- (front, back, neck).  A slot's operands load at ph 2 and its product is read at ph 1 two slots on:
    -- A = m0 x, B = c + m1 y + m2 z, the row = B + A and its mirror image B - A.
    ---------------------------------------------------------------------------
    p_xfa : process(xf_row, xf_r3, xf_ph, xf_i, xf_rp, xv_c)
        variable v_hi : unsigned(2 downto 0);
    begin
        if xf_rp(3 downto 2) = "11" then v_hi := to_unsigned(3, 3) + resize(xv_c, 3);
        else v_hi := '0' & xf_rp(3 downto 2); end if;
        if xf_row = 0 and xf_r3 = 0 and xf_ph = 0 then
            xf_rfa <= to_unsigned(C_MOVA, 8) + xf_i;
        else
            xf_rfa <= to_unsigned(C_MAT, 8) + resize(v_hi & xf_rp(1 downto 0), 8);
        end if;
    end process p_xfa;

    p_xfm : process(xf_run, xf_ph, xf_r3, xf_row, xv_x, xv_y, xv_z, rf_q, xr0, xr1, xr0m, xr1m, xrw, xrwm)
    begin
        xf_mld <= '0';
        xf_ma  <= xv_x;
        xf_mb  <= signed(rf_q(11 downto 0));
        if xf_run = '1' and xf_ph = 2 then
            if xf_row < 4 then
                xf_mld <= '1';
                case xf_r3 is
                    when "00"   => xf_ma <= xv_x;
                    when "01"   => xf_ma <= xv_y;
                    when others => xf_ma <= xv_z;
                end case;
            elsif xf_row = 4 then
                xf_mld <= '1';
                case xf_r3 is
                    when "00"   => xf_ma <= xr0(13 downto 2);  xf_mb <= xrw;
                    when "01"   => xf_ma <= xr1(13 downto 2);  xf_mb <= xrw;
                    when others => xf_ma <= xr0m(13 downto 2); xf_mb <= xrwm;
                end case;
            elsif xf_row = 5 and xf_r3 = 0 then
                xf_mld <= '1'; xf_ma <= xr1m(13 downto 2); xf_mb <= xrwm;
            end if;
        end if;
    end process p_xfm;

    p_xf : process(clk)
        variable v_v, v_vm : signed(23 downto 0);
        variable v_x : signed(13 downto 0);
        variable v_y : signed(13 downto 0);
        variable v_f : unsigned(1 downto 0);
        variable v_p : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            f_go    <= '0';
            xf_wdt  <= '0';
            sr_we   <= '0';
            -- a field begins once its vblank zone has started and the vertices are ready: the finder may read
            -- them, the engine starts its next pass
            if z_pend = '1' and xf_rdy = '1' and f_go = '0' then
                f_go <= '1'; z_pend <= '0'; xf_rdy <= '0'; xf_want <= '1'; sr_cur <= '1';
                xf_wd <= (others => '0');
            end if;
            -- the transform runs once the engine is parked and the finder has searched the field's last band
            -- (or, failing that, the zone has started)
            if xf_run = '0' then
                if xf_want = '1' and u_park = '1' and u_go = '0' and f_go = '0' and (z_pend = '1' or sc_all = '1') then
                    xf_want <= '0'; xf_run <= '1'; sr_cur <= '0';
                    xf_i <= (others => '0');
                    xf_ph <= "00"; xf_r3 <= "00"; xf_row <= "000"; xf_rp <= (others => '0');
                end if;
            else
                if xf_ph = 2 then
                    xf_ph <= "00";
                    if xf_r3 = 2 then xf_r3 <= "00"; xf_row <= xf_row + 1; else xf_r3 <= xf_r3 + 1; end if;
                else
                    xf_ph <= xf_ph + 1;
                end if;
                if xf_row < 4 and (xf_ph = 1 or (xf_ph = 0 and xf_r3 = 1)) then xf_rp <= xf_rp + 1; end if;
                if xf_row = 0 and xf_r3 = 0 and xf_ph = 1 then
                    xv_z <= signed(bs_q(29 downto 20)) & "00";
                    xv_c <= unsigned(bs_q(31 downto 30));
                    if xf_i >= C_M0 and xf_i < C_M1 then
                        xv_x <= signed(rf_q(11 downto 0)); xv_y <= signed(rf_q(23 downto 12));
                    else
                        xv_x <= signed(bs_q(9 downto 0)) & "00"; xv_y <= signed(bs_q(19 downto 10)) & "00";
                    end if;
                end if;
                if xf_row < 4 and xf_r3 = 1 and xf_ph = 1 then xa_c <= signed(rf_q); end if;
                v_p := resize(m_p(23 downto 11), 14);
                if xf_ph = 1 then
                    if xf_row < 4 or (xf_row = 4 and xf_r3 /= 2) then
                        case xf_r3 is
                            when "10"   => xa_a <= m_p;
                            when "00"   => xa_b <= xa_c + m_p;
                            when others => xa_b <= xa_b + m_p;
                        end case;
                    end if;
                    if xf_row = 4 and xf_r3 = 2 then xr0  <= xr0  + v_p; end if;
                    if xf_row = 5 and xf_r3 = 0 then xr1  <= xr1  + v_p; end if;
                    if xf_row = 5 and xf_r3 = 1 then xr0m <= xr0m + v_p; end if;
                    if xf_row = 5 and xf_r3 = 2 then xr1m <= xr1m + v_p; end if;
                end if;
                if xf_ph = 2 and xf_r3 = 1 and xf_row >= 1 and xf_row <= 4 then
                    v_v  := xa_b + xa_a;
                    v_vm := xa_b - xa_a;
                    case xf_row is
                        when "001"  => xr0 <= v_v(23 downto 10); xr0m <= v_vm(23 downto 10);
                        when "010"  => xr1 <= v_v(23 downto 10); xr1m <= v_vm(23 downto 10);
                        when "011"  => xrw <= v_v(21 downto 10); xrwm <= v_vm(21 downto 10);
                        when others => xf_f <= f_cls(v_v); xf_fm <= f_cls(v_vm);
                    end case;
                end if;
                if (xf_row = 5 and xf_r3 = 2 and xf_ph = 2) or xf_row = 6 then
                    if xf_row = 5 then v_x := xr0; v_y := xr1; v_f := xf_f;
                    else v_x := xr0m; v_y := xr1m; v_f := xf_fm; end if;
                    v_x := v_x + o_cx;
                    v_y := v_y + o_cy;
                    if v_x(13) = '1' then v_x := (others => '0'); end if;
                    if v_y(13) = '1' then v_y := (others => '0'); end if;
                    sr_wd <= "000000" & std_logic_vector(v_x(12 downto 0)) & std_logic_vector(v_y(12 downto 2))
                             & std_logic_vector(v_f);
                    if xf_row = 5 then
                        sr_we <= '1'; sr_wa <= '0' & xf_i;
                    else
                        if xf_i >= C_P0 then sr_we <= '1'; end if;
                        sr_wa <= '1' & xf_i;
                        if xf_i = C_NV - 1 then
                            xf_run <= '0'; xf_rdy <= '1';
                        else
                            xf_i <= xf_i + 1;
                        end if;
                        xf_ph <= "00"; xf_r3 <= "00"; xf_row <= "000"; xf_rp <= (others => '0');
                    end if;
                end if;
            end if;
            if s_zgo = '1' then
                sr_cur <= '0';
                z_pend <= '1';
                if z_pend = '1' then               -- the last field never began
                    if xf_wd = 2 then xf_wdt <= '1'; xf_wd <= (others => '0');
                    else xf_wd <= xf_wd + 1; end if;
                end if;
            end if;
        end if;
    end process p_xf;

    p_sr : process(clk)
    begin
        if rising_edge(clk) then
            if sr_we = '1' then sr_ram(to_integer(sr_wa)) <= sr_wd; end if;
            sr_q <= sr_ram(to_integer(sr_ra));
        end if;
    end process p_sr;

    ---------------------------------------------------------------------------
    -- [E] finder.  States: 1 the first word's address; 2 it is latched (L); 3 end a's address (A); 4 end b's (B);
    -- 5 a arrives, and the mirror image's a goes out (C); 6 the decision (W), the mirror image's b goes out and the
    -- next word is latched if this edge is done; 7, 8 the same two for the mirror image; 9 .. 12 an edge that
    -- starts in this band: dy and dx, |dx| and the row count, the rounded divide; 13 the append.
    -- 4 clocks an edge, 6 with its mirror image.
    ---------------------------------------------------------------------------
    sc_all <= '1' when sc_st = 0 and sr_cur = '1' and sc_nb >= s_bmax else '0';
    p_tp : process(clk) begin if rising_edge(clk) then tp_q <= C_TOPO(to_integer(sc_e)); end if; end process;
    sr_ra <= sc_a when sc_st = 3 else
             sc_b when sc_st = 4 else
             f_mir1(sc_a) when sc_st = 5 else
             f_mir1(sc_b);

    p_sc : process(clk)
        variable v_dr  : unsigned(8 downto 0);
        variable v_dd  : unsigned(9 downto 0);
        variable v_ya, v_yb : unsigned(10 downto 0);
        variable v_fa, v_fb, v_mn, v_l, v_g1, v_f2 : unsigned(1 downto 0);
        variable v_m   : unsigned(2 downto 0);
        variable v_fl  : std_logic;
        variable v_ale, v_acc : boolean;
        variable v_adx : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            sc_app <= '0';
            if dv_bsy = '1' then
                v_dr := dv_r(7 downto 0) & dv_n(14);
                v_dd := ('0' & v_dr) - ("00" & dv_d);
                if v_dd(9) = '0' then
                    dv_r <= v_dd(8 downto 0);
                    dv_n <= dv_n(13 downto 0) & '1';
                else
                    dv_r <= v_dr;
                    dv_n <= dv_n(13 downto 0) & '0';
                end if;
                if dv_cnt = 0 then dv_bsy <= '0'; else dv_cnt <= dv_cnt - 1; end if;
            end if;

            case sc_st is
                when 0 =>                          -- the next band, never more than one ahead of the walker
                    if sr_cur = '1' and sc_nb(8) = '0' and sc_nb < s_bmax
                       and sc_nb <= ('0' & wk_nxt(10 downto 3)) + 1 then
                        sc_band <= sc_nb(7 downto 0);
                        sc_e    <= (others => '0');
                        sc_st   <= 1;
                    end if;
                when 1 => sc_st <= 2;
                when 2 =>
                    sc_a   <= unsigned(tp_q(8 downto 0));
                    sc_b   <= unsigned(tp_q(17 downto 9));
                    sc_mf  <= tp_q(18);
                    sc_grp <= unsigned(tp_q(20 downto 19));
                    sc_fid <= unsigned(tp_q(22 downto 21));
                    if sc_e = C_NE - 1 then sc_fin <= '1'; else sc_fin <= '0'; end if;
                    sc_e   <= sc_e + 1;
                    sc_st  <= 3;
                when 3 => sc_st <= 4;
                when 4 => sc_va <= sr_q(25 downto 0); sc_st <= 5;
                when 5 => sc_vb <= sr_q(25 downto 0); sc_st <= 6;
                when 7 => sc_vb <= sr_q(25 downto 0); sc_st <= 8;
                when 6 | 8 =>
                    v_ya := unsigned(sc_va(12 downto 2)); v_yb := unsigned(sc_vb(12 downto 2));
                    v_fa := unsigned(sc_va(1 downto 0));  v_fb := unsigned(sc_vb(1 downto 0));
                    v_ale := (v_ya <= v_yb);
                    if v_ale then
                        sc_xt <= unsigned(sc_va(25 downto 13)); sc_yt <= v_ya;
                        sc_xb <= unsigned(sc_vb(25 downto 13)); sc_yb <= v_yb;
                    else
                        sc_xt <= unsigned(sc_vb(25 downto 13)); sc_yt <= v_yb;
                        sc_xb <= unsigned(sc_va(25 downto 13)); sc_yb <= v_ya;
                    end if;
                    v_m := ('0' & v_fa) + ('0' & v_fb);
                    if v_fa < v_fb then v_mn := v_fa; else v_mn := v_fb; end if;
                    if f_flags(0) = '1' then v_g1 := "01"; else v_g1 := "10"; end if;
                    if sc_grp = "10" then               -- skull and neck: both ends must face the viewer
                        case v_mn is
                            when "11"   => v_l := "11";
                            when "10"   => v_l := "10";
                            when "01"   => v_l := v_g1;
                            when others => v_l := '0' & f_flags(0);
                        end case;
                    else
                        if v_m >= 5 then v_l := "11";
                        elsif v_m >= 3 then v_l := "10";
                        elsif v_m = 2 then v_l := v_g1;
                        else v_l := '0' & f_flags(0); end if;
                    end if;
                    if sc_grp = "01" and f_flags(1) = '0' then v_l := "00"; end if;
                    v_f2 := sc_fid;                     -- the two eyes change places on the mirror side
                    if sc_st = 8 and (sc_fid = "01" or sc_fid = "10") then v_f2 := not sc_fid; end if;
                    case v_f2 is
                        when "01"   => v_fl := f_flags(2);
                        when "10"   => v_fl := f_flags(3);
                        when "11"   => v_fl := f_flags(4);
                        when others => v_fl := '0';
                    end case;
                    sc_lvl <= v_l;
                    sc_flr <= v_fl;
                    v_acc := (v_l /= "00" or v_fl = '1')
                             and ((v_ale and v_ya(10 downto 3) = sc_band) or (not v_ale and v_yb(10 downto 3) = sc_band));
                    if sc_st = 6 and sc_mf = '1' then   -- the mirror image is already on its way
                        sc_va   <= sr_q(25 downto 0);
                        sc_ret2 <= '1';
                        if v_acc then sc_st <= 9; else sc_st <= 7; end if;
                    else                                -- this edge is done: the next word
                        sc_a   <= unsigned(tp_q(8 downto 0));
                        sc_b   <= unsigned(tp_q(17 downto 9));
                        sc_mf  <= tp_q(18);
                        sc_grp <= unsigned(tp_q(20 downto 19));
                        sc_fid <= unsigned(tp_q(22 downto 21));
                        if sc_e = C_NE - 1 then sc_fin <= '1'; else sc_fin <= '0'; end if;
                        sc_e    <= sc_e + 1;
                        sc_ret2 <= '0';
                        sc_end  <= sc_fin;
                        if v_acc then
                            sc_st <= 9;
                        elsif sc_fin = '1' then
                            sc_st <= 0; sc_nb <= sc_nb + 1;
                        else
                            sc_st <= 3;
                        end if;
                    end if;
                when 9 =>
                    sc_dy <= sc_yb - sc_yt;
                    sc_dx <= signed('0' & sc_xb) - signed('0' & sc_xt);
                    sc_st <= 10;
                when 10 =>
                    if sc_dx(13) = '1' then v_adx := unsigned(-sc_dx); sc_neg <= '1';
                    else v_adx := unsigned(sc_dx); sc_neg <= '0'; end if;
                    if v_adx(13 downto 10) /= "0000" then sc_adx <= to_unsigned(1023, 10);
                    else sc_adx <= v_adx(9 downto 0); end if;
                    if sc_dy(10 downto 8) /= "000" then
                        sc_n <= to_unsigned(255, 8); dv_d <= to_unsigned(255, 8);
                    elsif sc_dy(7 downto 0) = 0 then
                        sc_n <= to_unsigned(1, 8); dv_d <= to_unsigned(1, 8);
                    else
                        sc_n <= sc_dy(7 downto 0); dv_d <= sc_dy(7 downto 0);
                    end if;
                    if sc_dy = 0 then sc_fl <= '0'; else sc_fl <= sc_flr; end if;
                    sc_st <= 11;
                when 11 =>                         -- |dx| * 16 / rows, rounded: 15 quotient bits
                    dv_n   <= ('0' & sc_adx & "0000") + resize(sc_n(7 downto 1), 15);
                    dv_r   <= (others => '0');
                    dv_cnt <= to_unsigned(14, 4);
                    dv_bsy <= '1';
                    sc_st  <= 12;
                when 12 =>
                    if dv_bsy = '0' then sc_st <= 13; end if;
                when others =>
                    if ap_ok = '1' then
                        sc_app <= '1';
                        if sc_ret2 = '1' then sc_st <= 7;
                        elsif sc_end = '1' then sc_st <= 0; sc_nb <= sc_nb + 1;
                        else sc_st <= 3; end if;
                    end if;
            end case;

            if s_zgo = '1' then
                sc_st  <= 0;
                sc_nb  <= (others => '0');
                sc_app <= '0';
                dv_bsy <= '0';
            end if;
        end if;
    end process p_sc;

    -- the record as appended: waiting, rows to wait = first row - the next row to be walked (0 .. 15)
    p_rec : process(sc_yt, wk_nxt, sc_lvl, sc_fl, sc_n, sc_neg, dv_n, sc_xt)
        variable v_q : unsigned(11 downto 0);
    begin
        v_q := ('0' & sc_yt) - ('0' & wk_nxt);
        if v_q(11) = '1' then v_q := (others => '0');
        elsif v_q(10 downto 4) /= "0000000" then v_q := to_unsigned(15, 12); end if;
        sc_rec <= '1' & std_logic_vector(v_q(3 downto 0)) & std_logic_vector(sc_lvl) & sc_fl & std_logic_vector(sc_n)
                  & sc_neg & std_logic_vector(dv_n(13 downto 0)) & std_logic_vector(sc_xt) & "0000";
    end process p_rec;

    ---------------------------------------------------------------------------
    -- active table.  The walker's write-back and the finder's append share the write port: an append waits a clock
    -- in which the walker is about to write.
    ---------------------------------------------------------------------------
    ap_ok <= '0' when wk_st = 3 or wk_st = 6 or act_n = 255 else '1';
    aw_we <= ac_we or sc_app;
    aw_a  <= ac_wa when ac_we = '1' else act_n;
    aw_d  <= ac_wd when ac_we = '1' else sc_rec;
    p_ac0 : process(clk) begin if rising_edge(clk) then
        if aw_we = '1' then ac0(to_integer(aw_a)) <= aw_d(15 downto 0); end if;
        ac_q(15 downto 0) <= ac0(to_integer(wk_i)); end if; end process;
    p_ac1 : process(clk) begin if rising_edge(clk) then
        if aw_we = '1' then ac1(to_integer(aw_a)) <= aw_d(31 downto 16); end if;
        ac_q(31 downto 16) <= ac1(to_integer(wk_i)); end if; end process;
    p_ac2 : process(clk) begin if rising_edge(clk) then
        if aw_we = '1' then ac2(to_integer(aw_a)) <= aw_d(47 downto 32); end if;
        ac_q(47 downto 32) <= ac2(to_integer(wk_i)); end if; end process;

    ---------------------------------------------------------------------------
    -- [F] walker.  A row is walked once its band has been searched and the beam has reached the row before it; a walk
    -- that starts late (or to catch up) steps the records without drawing.  States: 1 the first address; 2 a record
    -- arrives (H); 3 its step (S), and for one that only waits or was appended during this walk the write-back;
    -- 4 .. 6 the run: its far end, +- the stroke box, clamp and the write-back; 7 a word a clock.
    -- 2 clocks a waiting record, 5 + words an active one.
    ---------------------------------------------------------------------------
    p_wk : process(clk)
        variable v_k, v_t, v_k1, v_t1 : unsigned(1 downto 0);
        variable v_n1  : unsigned(7 downto 0);
        variable v_xh  : signed(18 downto 0);
        variable v_m16 : unsigned(15 downto 0);
        variable v_ks  : unsigned(15 downto 0);
        variable v_head, v_wait, v_z, v_vis : boolean;
        variable v_lo13, v_hi13 : signed(12 downto 0);
        variable v_lo, v_hi : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            ac_we  <= '0';
            p1_v   <= '0';
            p1f_v  <= '0';
            wk_apd <= sc_app;
            if sc_app = '1' then act_n <= act_n + 1; end if;
            if s_avr = '1' then ln_new <= '1';
            elsif s_hcnt(11 downto 7) /= "00000" then ln_new <= '0'; end if;
            if wk_nxt <= s_row and ('0' & wk_nxt(10 downto 3)) < sc_nb and s_zgo = '0' then wk_can <= '1';
            else wk_can <= '0'; end if;

            case wk_st is
                when 0 =>
                    if wk_can = '1' and sc_app = '0' then
                        if wk_nxt = s_row and (ln_new = '1' or s_row = 0) then wk_blind <= '0';
                        else wk_blind <= '1'; end if;
                        if s_avr = '0' then ln_new <= '0'; end if;
                        wk_nxt <= wk_nxt + 1;
                        wk_end <= act_n;
                        wk_i <= (others => '0'); wk_j <= (others => '0');
                        wk_cp <= '0';
                        wk_st <= 1;
                    end if;
                when 1 => wk_st <= 2;
                when 2 =>
                    if sc_app = '1' or wk_apd = '1' then
                        null;                      -- an append is landing: let the read settle
                    elsif wk_i = act_n then
                        act_n <= wk_j;
                        wk_st <= 0;
                    else
                        e_w   <= ac_q(47);
                        e_q   <= unsigned(ac_q(46 downto 43));
                        e_lvl <= unsigned(ac_q(42 downto 41));
                        e_fl  <= ac_q(40);
                        e_n   <= unsigned(ac_q(39 downto 32));
                        e_sg  <= ac_q(31);
                        e_m   <= unsigned(ac_q(30 downto 17));
                        e_x   <= unsigned(ac_q(16 downto 0));
                        if wk_i = wk_end then wk_cp <= '1'; e_cp <= '1'; else e_cp <= wk_cp; end if;
                        wk_i  <= wk_i + 1;
                        wk_st <= 3;
                    end if;
                when 3 =>
                    v_wait := (e_w = '1' and e_q /= 0);
                    if e_w = '1' then v_k := "00"; v_t := s_p;
                    else v_k := e_q(3 downto 2); v_t := e_q(1 downto 0); end if;
                    v_head := (e_n /= 0);
                    if v_head then
                        if e_sg = '0' then v_xh := signed(resize(e_x, 19)) + signed(resize(e_m, 19));
                        else               v_xh := signed(resize(e_x, 19)) - signed(resize(e_m, 19)); end if;
                        v_n1 := e_n - 1;
                        if v_k > s_p then v_k1 := v_k; else v_k1 := v_k + 1; end if;
                        v_t1 := s_p;
                    else
                        v_xh := signed(resize(e_x, 19));
                        v_n1 := (others => '0');
                        if v_k < v_t then v_k1 := v_k; else v_k1 := v_t; end if;
                        v_t1 := v_t - 1;
                    end if;
                    v_m16 := resize(e_m, 16);
                    case v_k1 is
                        when "00"   => v_ks := (others => '0');
                        when "01"   => v_ks := v_m16;
                        when "10"   => v_ks := shift_left(v_m16, 1);
                        when others => v_ks := shift_left(v_m16, 1) + v_m16;
                    end case;
                    c_xh <= v_xh;
                    c_ks <= v_ks;
                    c_xf <= e_x(16 downto 6);
                    if e_m /= 0 and e_sg = '0' then c_pos <= '1'; else c_pos <= '0'; end if;
                    if e_m /= 0 and e_sg = '1' then c_neg <= '1'; else c_neg <= '0'; end if;
                    if e_lvl /= 0 and wk_blind = '0' then c_stamp <= '1'; else c_stamp <= '0'; end if;
                    if v_head and wk_blind = '0' then c_fill <= e_fl; else c_fill <= '0'; end if;
                    if v_n1 /= 0 or v_t1 /= 0 then c_alive <= '1'; else c_alive <= '0'; end if;
                    c_rec <= '0' & std_logic_vector(v_k1) & std_logic_vector(v_t1) & std_logic_vector(e_lvl) & e_fl
                             & std_logic_vector(v_n1) & e_sg & std_logic_vector(e_m) & std_logic_vector(v_xh(16 downto 0));
                    if e_cp = '1' or v_wait then
                        ac_we <= '1'; ac_wa <= wk_j;
                        wk_j  <= wk_j + 1;
                        if e_cp = '1' then
                            ac_wd <= e_w & std_logic_vector(e_q) & std_logic_vector(e_lvl) & e_fl & std_logic_vector(e_n)
                                     & e_sg & std_logic_vector(e_m) & std_logic_vector(e_x);
                        else
                            ac_wd <= '1' & std_logic_vector(e_q - 1) & std_logic_vector(e_lvl) & e_fl & std_logic_vector(e_n)
                                     & e_sg & std_logic_vector(e_m) & std_logic_vector(e_x);
                        end if;
                        wk_st <= 2;
                    else
                        wk_st <= 4;
                    end if;
                when 4 =>                          -- the far end of the run: k rows of slope back
                    if c_pos = '1' then c_xt <= c_xh - signed(resize(c_ks, 19));
                    else                c_xt <= c_xh + signed(resize(c_ks, 19)); end if;
                    wk_st <= 5;
                when 5 =>                          -- half open: a run ends one sixty-fourth short of its far end
                    if c_pos = '1' then
                        v_lo13 := c_xt(18 downto 6); v_hi13 := c_xh(18 downto 6); v_z := (c_xh(5 downto 0) = "000000");
                    elsif c_neg = '1' then
                        v_lo13 := c_xh(18 downto 6); v_hi13 := c_xt(18 downto 6); v_z := (c_xt(5 downto 0) = "000000");
                    else
                        v_lo13 := c_xh(18 downto 6); v_hi13 := c_xh(18 downto 6); v_z := false;
                    end if;
                    r_lo <= resize(v_lo13, 14) - s_phl;
                    if v_z then r_hi <= resize(v_hi13, 14) + s_phrm;
                    else        r_hi <= resize(v_hi13, 14) + s_phr; end if;
                    wk_st <= 6;
                when 6 =>
                    v_lo := r_lo; v_hi := r_hi;
                    v_vis := (r_hi(13) = '0') and not (r_lo > s_wm1);
                    if v_lo(13) = '1' then v_lo := (others => '0'); end if;
                    if v_hi > s_wm1 then v_hi := s_wm1; end if;
                    st_lo <= unsigned(v_lo(10 downto 0));
                    st_hi <= unsigned(v_hi(10 downto 0));
                    st_cur <= unsigned(v_lo(10 downto 3));
                    st_first <= '1';
                    if c_alive = '1' then
                        ac_we <= '1'; ac_wa <= wk_j; ac_wd <= c_rec;
                        wk_j <= wk_j + 1;
                    end if;
                    if c_stamp = '1' and v_vis then st_on <= '1'; else st_on <= '0'; end if;
                    if (c_stamp = '1' and v_vis) or c_fill = '1' then wk_st <= 7; else wk_st <= 2; end if;
                when others =>
                    p1_v     <= st_on;
                    p1_a     <= st_cur;
                    p1_first <= st_first;
                    if st_cur = st_hi(10 downto 3) then p1_last <= '1'; else p1_last <= '0'; end if;
                    p1f_v    <= c_fill and st_first;
                    p1f_a    <= c_xf(10 downto 4);
                    p1f_b    <= c_xf(3 downto 0);
                    st_first <= '0';
                    if st_on = '0' or st_cur = st_hi(10 downto 3) then
                        wk_st <= 2;
                    else
                        st_cur <= st_cur + 1;
                    end if;
            end case;

            if s_zgo = '1' then
                act_n  <= (others => '0');
                wk_nxt <= (others => '0');
                wk_st  <= 0;
            end if;
        end if;
    end process p_wk;

    -- stamper: the word read a clock ago, each pixel of the run raised to the edge's level; the fill bit flipped
    p_st : process(clk)
        variable v_q : std_logic_vector(15 downto 0);
        variable v_o : unsigned(1 downto 0);
        variable v_in : boolean;
    begin
        if rising_edge(clk) then
            if s_row(0) = '0' then v_q := lba_q; else v_q := lbb_q; end if;
            lw_we <= p1_v;
            lw_a  <= p1_a;
            for i in 0 to 7 loop
                v_o := unsigned(v_q(2 * i + 1 downto 2 * i));
                v_in := (p1_first = '0' or i >= to_integer(st_lo(2 downto 0)))
                        and (p1_last = '0' or i <= to_integer(st_hi(2 downto 0)));
                if v_in and e_lvl > v_o then
                    lw_d(2 * i + 1 downto 2 * i) <= std_logic_vector(e_lvl);
                else
                    lw_d(2 * i + 1 downto 2 * i) <= std_logic_vector(v_o);
                end if;
            end loop;
            if s_row(0) = '0' then v_q := fba_q; else v_q := fbb_q; end if;
            fw_we <= p1f_v;
            fw_a  <= p1f_a;
            for i in 0 to 15 loop
                if i = to_integer(p1f_b) then fw_d(i) <= not v_q(i); else fw_d(i) <= v_q(i); end if;
            end loop;
        end if;
    end process p_st;

    -- vblank sweep: both banks emptied (the bank built past the last row is never shown)
    p_cl : process(clk)
    begin
        if rising_edge(clk) then
            if s_zgo = '1' then
                cl_run <= '1'; cl_a <= (others => '0');
            elsif cl_run = '1' then
                cl_a <= cl_a + 1;
                if cl_a = 255 then cl_run <= '0'; end if;
            end if;
        end if;
    end process p_cl;

    -- the bank being built takes the stamper; the other the display read and its clear
    lba_ra <= st_cur when s_row(0) = '0' else dx0(10 downto 3);
    lbb_ra <= st_cur when s_row(0) = '1' else dx0(10 downto 3);
    fba_ra <= '0' & c_xf(10 downto 4) when s_row(0) = '0' else '0' & dx0(10 downto 4);
    fbb_ra <= '0' & c_xf(10 downto 4) when s_row(0) = '1' else '0' & dx0(10 downto 4);
    lba_we <= '1' when cl_run = '1' else lw_we when s_row(0) = '0' else dp_cwe;
    lbb_we <= '1' when cl_run = '1' else lw_we when s_row(0) = '1' else dp_cwe;
    lba_wa <= cl_a when cl_run = '1' else lw_a when s_row(0) = '0' else dp_cwa;
    lbb_wa <= cl_a when cl_run = '1' else lw_a when s_row(0) = '1' else dp_cwa;
    lba_wd <= lw_d when cl_run = '0' and s_row(0) = '0' else (others => '0');
    lbb_wd <= lw_d when cl_run = '0' and s_row(0) = '1' else (others => '0');
    fba_we <= '1' when cl_run = '1' else fw_we when s_row(0) = '0' else dp_fwe;
    fbb_we <= '1' when cl_run = '1' else fw_we when s_row(0) = '1' else dp_fwe;
    fba_wa <= cl_a when cl_run = '1' else '0' & fw_a when s_row(0) = '0' else dp_fwa;
    fbb_wa <= cl_a when cl_run = '1' else '0' & fw_a when s_row(0) = '1' else dp_fwa;
    fba_wd <= fw_d when cl_run = '0' and s_row(0) = '0' else (others => '0');
    fbb_wd <= fw_d when cl_run = '0' and s_row(0) = '1' else (others => '0');
    p_lba : process(clk) begin if rising_edge(clk) then
        if lba_we = '1' then lba(to_integer(lba_wa)) <= lba_wd; end if;
        lba_q <= lba(to_integer(lba_ra)); end if; end process;
    p_lbb : process(clk) begin if rising_edge(clk) then
        if lbb_we = '1' then lbb(to_integer(lbb_wa)) <= lbb_wd; end if;
        lbb_q <= lbb(to_integer(lbb_ra)); end if; end process;
    p_fba : process(clk) begin if rising_edge(clk) then
        if fba_we = '1' then fba(to_integer(fba_wa)) <= fba_wd; end if;
        fba_q <= fba(to_integer(fba_ra)); end if; end process;
    p_fbb : process(clk) begin if rising_edge(clk) then
        if fbb_we = '1' then fbb(to_integer(fbb_wa)) <= fbb_wd; end if;
        fbb_q <= fbb(to_integer(fbb_ra)); end if; end process;

    ---------------------------------------------------------------------------
    -- [G] pixel path.  0: the word's address (every 8th / 16th pixel); 1: it arrives, cleared a clock later;
    -- 2: the pixel's level and fill parity; 3: its colour; 4, 5: [1 2 1]; 6: luma scale and the blanking gate.
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_lq, v_fq : std_logic_vector(15 downto 0);
        variable v_in : std_logic;
        variable v_c  : std_logic_vector(19 downto 0);
    begin
        if rising_edge(clk) then
            if g_avid = '1' then dx0 <= dx0 + 1; else dx0 <= (others => '0'); end if;
            if s_row(0) = '1' then v_lq := lba_q; v_fq := fba_q; else v_lq := lbb_q; v_fq := fbb_q; end if;
            if dx0(2 downto 0) = "001" then lsh <= v_lq; else lsh <= "00" & lsh(15 downto 2); end if;
            if dx0(3 downto 0) = "0001" then fsh <= v_fq; else fsh <= '0' & fsh(15 downto 1); end if;
            dp_cwe <= '0'; dp_fwe <= '0';
            if g_avid = '1' and dx0(2 downto 0) = "001" then dp_cwe <= '1'; dp_cwa <= dx0(10 downto 3); end if;
            if g_avid = '1' and dx0(3 downto 0) = "0001" then dp_fwe <= '1'; dp_fwa <= '0' & dx0(10 downto 4); end if;
            v_in := dp_par xor fsh(0);
            if av(2) = '0' then dp_par <= '0'; else dp_par <= v_in; end if;
            if av(2) = '0' then
                s_y3 <= to_unsigned(64, 10); s_u3 <= to_unsigned(512, 10); s_v3 <= to_unsigned(512, 10);
            else
                if lsh(1 downto 0) /= "00" then v_c := c_col(to_integer(unsigned(lsh(1 downto 0))));
                elsif v_in = '1' then v_c := c_col(3);
                else v_c := c_col(0); end if;
                s_y3 <= unsigned(v_c(19 downto 12)) & "00";
                s_u3 <= unsigned(v_c(11 downto 6)) & "0000";
                s_v3 <= unsigned(v_c(5 downto 0)) & "0000";
            end if;
        end if;
    end process p_pix;

    p_out : process(clk)
        variable v_s : unsigned(11 downto 0);
        variable v_dl : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            s_d1(0) <= s_y3; s_d1(1) <= s_u3; s_d1(2) <= s_v3;
            s_d2 <= s_d1;
            v_s := resize(s_y3, 12) + shift_left(resize(s_d1(0), 12), 1) + resize(s_d2(0), 12);
            s_y5 <= v_s(11 downto 2);
            v_s := resize(s_u3, 12) + shift_left(resize(s_d1(1), 12), 1) + resize(s_d2(1), 12);
            s_u5 <= v_s(11 downto 2);
            v_s := resize(s_v3, 12) + shift_left(resize(s_d1(2), 12), 1) + resize(s_d2(2), 12);
            s_v5 <= v_s(11 downto 2);
            if s_y5 > 64 then v_dl := s_y5 - 64; else v_dl := (others => '0'); end if;
            if av(C_AV - 1) = '1' then
                s_y6 <= s_y5 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
                s_u6 <= s_u5; s_v6 <= s_v5;
            else
                s_y6 <= to_unsigned(64, 10); s_u6 <= to_unsigned(512, 10); s_v6 <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s_y6);
    data_out.u       <= std_logic_vector(s_u6);
    data_out.v       <= std_logic_vector(s_v6);
    data_out.hsync_n <= s_hsync_sr(C_LAT - 1);
    data_out.vsync_n <= s_vsync_sr(C_LAT - 1);
    data_out.field_n <= data_in.field_n;
    data_out.avid    <= av(C_AV);
end architecture bishop2;
