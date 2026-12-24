-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Bishop II XYZ v0.1.0 -- the wireframe head of Bishop II for an X-Y monitor: 1 V R = X, G = Y, B = Z (beam level).
-- 391 vertices and 809 edges turned in true 3D, not scanned as a picture but drawn by the beam, edge after edge.
--
--   K1  Mouth    shut .. at rest .. jaw wide open     K2  Nod         chin down .. level .. chin up
--   K3  Light    a lamp carried round the head        K4  Expression  neutral, happy, sad, angry, surprised
--   K5  Life     sway, blinks, glances                K6  Camera      how far it talks / follows the picture
--   S7  Jacks    X Y Z / Z Y X (the other order of the colour pair)     S8  Facets  Off / On
--   S9  Skin     Solid / Glass                        S10 Pulse       light running along the wires
--   S11 Source   Osc / Video                          P12 TURN        80 degrees to either side
--
--   [C] ENGINE     Bishop II's: a 24-bit microcoded machine, once a field: the controls, the head's life, the morphs
--                  blended into the 62 moved vertices, the matrix; new: the lamp.  About 20,000 clocks.
--   [D] TRANSFORM  hardwired, after the engine: every stored vertex through five matrix rows (x, y, depth, how far it
--                  faces the viewer, how far it faces the lamp), its mirror image from the same products, perspective,
--                  into the vertex RAM: x, y (8192 to the square) and a beam level.  65 clocks a vertex.
--   [E] WALKER     the edges lie in the trail ROM as 67 smooth trails (gen/bxprog.py).  The walker reads the next
--                  vertex of the trail and works out the edge: 16 .. 256 steps, so that the beam goes at 4 .. 8 units a
--                  step without a division; the level is trimmed for the difference and runs evenly from end to end.
--   [F] BEAM       one stroke a video line: the beam goes to a place a little before the edge with Z off, waits there,
--                  runs in, draws edge after edge of the trail until the next one does not fit into the line, and runs
--                  out.  Strokes join where one fades out while the next fades in on the same place.  An edge that
--                  faces away on both ends is passed dark in 16 steps, or skipped at the start of a line.
--                  A pass over the head takes 120 - 180 lines.
-- xyb_sync (timing), xyb_beam (soft beam) and xgl_out_matrix (output, M. Rempes) are shared by the X-Y programs.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.core_config_pkg.all;
use work.bishop2_xyz_pkg.all;
use work.all;

architecture bishop2_xyz of program_top is
    constant C_LAT : integer := 24;                                     -- = processing_delay_clks
    constant C_CX  : integer := 4096;                                   -- the head's place on the square
    constant C_CY  : integer := 3372;

    attribute no_rw_check : boolean;
    attribute ram_style : string;

    -- ==== [A] timing, switches ====
    signal s_sd, s_cbr, s_act, s_go, s_zone, s_zgo : std_logic;
    signal s_fmt  : unsigned(1 downto 0);
    signal s_inj  : std_logic_vector(2 downto 0);
    signal s_tick : unsigned(9 downto 0);
    signal q_av   : std_logic;
    signal s_long : std_logic := '0';
    signal s_tm   : unsigned(13 downto 0) := (others => '0');           -- 2^-14 s
    signal s_facet, s_glass, s_pulse : std_logic := '0';

    -- ==== [B] camera: left - right, top - bottom and total light (about 100,000 samples a field at every timing) ====
    signal s_avq  : std_logic := '0';
    signal cm_h   : unsigned(10 downto 0) := (others => '0');
    signal cm_v, cm_vl : unsigned(10 downto 0) := (others => '0');
    signal cm_hw  : unsigned(10 downto 0) := to_unsigned(640, 11);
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
    signal u_wlast, u_we : std_logic := '0';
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
    signal xf_run, xf_want, f_go, xf_wdt : std_logic := '0';
    signal xf_wd  : unsigned(1 downto 0) := (others => '0');
    signal xf_i   : unsigned(7 downto 0) := (others => '0');
    signal xf_ph, xf_r3 : unsigned(1 downto 0) := (others => '0');      -- clock of a slot, slot of a row
    signal xf_row : unsigned(2 downto 0) := (others => '0');
    signal xf_rp  : unsigned(4 downto 0) := (others => '0');
    signal xf_rfa : unsigned(7 downto 0);
    signal xf_iris : std_logic := '0';
    signal xv_x, xv_y, xv_z : signed(11 downto 0) := (others => '0');
    signal xv_c   : unsigned(1 downto 0) := (others => '0');
    signal xa_a, xa_b, xa_c : signed(23 downto 0) := (others => '0');
    signal xr0, xr1, xr0m, xr1m : signed(13 downto 0) := (others => '0');
    signal xrw, xrwm : signed(11 downto 0) := (others => '0');
    signal xf_f, xf_fm, xf_s, xf_sm : unsigned(5 downto 0) := (others => '0');   -- facing the viewer, the lamp
    signal xf_m, xf_mm, xf_z, xf_zm : unsigned(5 downto 0) := (others => '0');   -- the smaller; with Glass
    -- projected vertices: x [31:19], y [18:6], level [5:0]; index 256 + i is the mirror image of i.  One bank: the
    -- walker may meet the head half moved, a sixtieth of a second's motion apart
    type t_sr is array (0 to 511) of std_logic_vector(31 downto 0);
    signal sr_ram : t_sr := (others => (others => '0'));
    attribute ram_style of sr_ram : signal is "block";
    attribute no_rw_check of sr_ram : signal is true;
    signal sr_we  : std_logic := '0';
    signal sr_wa  : unsigned(8 downto 0) := (others => '0');
    signal sr_ra  : unsigned(8 downto 0) := (others => '0');
    signal sr_wd  : std_logic_vector(31 downto 0) := (others => '0');
    signal sr_q, sr_d : std_logic_vector(31 downto 0) := (others => '0');

    -- ==== [E] walker ====
    signal w_c    : unsigned(3 downto 0) := (others => '0');
    signal w_i    : unsigned(9 downto 0) := (others => '0');            -- the next word of the trail ROM
    signal tr_q, tr_d : std_logic_vector(10 downto 0) := (others => '0');
    signal w_st, w_fc : std_logic := '0';                               -- a trail starts here; the edge is a facet
    signal w_u    : unsigned(7 downto 0) := (others => '0');            -- how far the pulse is past this vertex
    signal w_wt   : unsigned(3 downto 0) := "1000";
    signal w_z    : unsigned(5 downto 0) := (others => '0');
    signal w_xa, w_ya, w_xb, w_yb : unsigned(12 downto 0) := (others => '0');
    signal w_za, w_zb : unsigned(7 downto 0) := (others => '0');
    signal w_dx, w_dy : signed(13 downto 0) := (others => '0');
    signal w_ax, w_ay, w_mx, w_mn : unsigned(12 downto 0) := (others => '0');
    signal w_ln   : unsigned(13 downto 0) := (others => '0');
    signal w_o    : unsigned(2 downto 0) := (others => '0');            -- 16 x 2^o steps
    signal w_m    : unsigned(1 downto 0) := (others => '0');
    signal w_hid, w_pass : std_logic := '0';
    signal w_ta, w_tb : unsigned(7 downto 0) := (others => '0');
    signal w_dz   : signed(8 downto 0) := (others => '0');
    -- the edge, ready for the beam
    signal p_rdy, p_brk, p_hid, p_fit, p_take : std_logic := '0';
    signal p_sx, p_sy : signed(15 downto 0) := (others => '0');         -- a step, 8 fraction bits
    signal p_xs, p_ys : signed(14 downto 0) := (others => '0');         -- 16 steps before the edge
    signal p_za   : unsigned(7 downto 0) := (others => '0');
    signal p_zs   : signed(12 downto 0) := (others => '0');
    signal p_n    : unsigned(8 downto 0) := (others => '0');

    -- ==== [F] beam ====
    type t_bst is (B_FIND, B_WAIT, B_SETTLE, B_RUN, B_DRAW, B_OUT);
    signal b_st   : t_bst := B_FIND;
    signal b_div  : unsigned(1 downto 0) := (others => '0');
    signal b_ce   : std_logic := '0';
    signal b_sc   : unsigned(7 downto 0) := (others => '0');
    signal c_set  : unsigned(7 downto 0) := (others => '1');            -- clocks to settle
    signal c_bud, b_lim, b_left : unsigned(8 downto 0) := (others => '0');       -- steps a line may take
    signal b_ps   : unsigned(1 downto 0) := (others => '0');            -- the pass: moves the joints about
    signal b_n    : unsigned(7 downto 0) := (others => '0');
    signal b_x, b_y : signed(22 downto 0) := (others => '0');
    signal b_sx, b_sy : signed(15 downto 0) := (others => '0');
    signal b_z    : unsigned(15 downto 0) := (others => '0');
    signal b_zs   : signed(12 downto 0) := (others => '0');
    signal b_on   : std_logic := '0';
    signal o_x, o_y : unsigned(12 downto 0) := (others => '0');
    signal o_z    : unsigned(7 downto 0) := (others => '0');
    signal q_r, q_g, q_b : unsigned(9 downto 0);

    -- 0 .. 63: facing the viewer (full from 11 degrees off edge-on), and the lamp (the matrix row holds the ambient)
    function f_ramp(v : signed(23 downto 0)) return unsigned is
    begin
        if v(23) = '1' then return to_unsigned(0, 6);
        elsif v(22 downto 15) /= "00000000" then return to_unsigned(63, 6);
        else return unsigned(v(14 downto 9)); end if;
    end function;
    function f_lamp(v : signed(23 downto 0)) return unsigned is
    begin
        if v(23) = '1' or v(22 downto 14) = "000000000" then return to_unsigned(8, 6);
        elsif v(22 downto 17) /= "000000" then return to_unsigned(63, 6);
        else return unsigned(v(16 downto 11)); end if;
    end function;
    -- held at the edge of the square
    function f_edge(v : signed(14 downto 0)) return unsigned is
    begin
        if v(14) = '1' then return to_unsigned(0, 13);
        elsif v(13) = '1' then return to_unsigned(8191, 13);
        else return unsigned(v(12 downto 0)); end if;
    end function;
    -- a level trimmed for the beam's pace: the slower, the darker
    function f_trim(z : unsigned(7 downto 0); m : unsigned(1 downto 0)) return unsigned is
    begin
        case m is
            when "00"   => return z - shift_right(z, 2);
            when "11"   => return z;
            when others => return z - shift_right(z, 3);
        end case;
    end function;
begin

    ---------------------------------------------------------------------------
    -- [A] timing, switches, the budget of a line
    ---------------------------------------------------------------------------
    sync : entity work.xyb_sync
        generic map (G_LAT => C_LAT, G_HDMI => C_ENABLE_HDMI)
        port map (clk => clk, tid => registers_in(8)(3 downto 0), swap => registers_in(6)(0),
                  hsync_n => data_in.hsync_n, vsync_n => data_in.vsync_n, avid => data_in.avid, field_n => data_in.field_n,
                  q_hsync_n => data_out.hsync_n, q_vsync_n => data_out.vsync_n, q_avid => q_av, q_field_n => data_out.field_n,
                  act => s_act, inj => s_inj, sd => s_sd, cb_r => s_cbr, fmt => s_fmt, go => s_go,
                  zone => s_zone, zgo => s_zgo, tick => s_tick);

    p_ctrl : process(clk)
    begin
        if rising_edge(clk) then
            s_long <= s_fmt(0) or s_fmt(1);
            -- a step is 1, 2, 4 clocks; settle + run-in + budget + fade have to fit into the active line
            case to_integer(s_fmt) is
                when 0      => c_set <= to_unsigned(128, 8); c_bud <= to_unsigned(504, 9); cm_xm <= "001";
                               cm_hw <= to_unsigned(360, 11);
                               cm_ym <= cm_vl(9) or (cm_vl(8) and cm_vl(7));
                when 1      => c_set <= to_unsigned(200, 8); c_bud <= to_unsigned(480, 9); cm_xm <= "011";
                               cm_hw <= to_unsigned(640, 11);
                               cm_ym <= '1';
                when others => c_set <= to_unsigned(200, 8); c_bud <= to_unsigned(384, 9); cm_xm <= "111";
                               cm_hw <= to_unsigned(960, 11);
                               cm_ym <= cm_vl(10);
            end case;
            if s_zgo = '1' then
                s_tm    <= s_tm + resize(s_tick, 14);
                s_facet <= registers_in(6)(1);
                s_glass <= registers_in(6)(2);
                s_pulse <= registers_in(6)(3);
            end if;
        end if;
    end process p_ctrl;

    ---------------------------------------------------------------------------
    -- [B] camera: three sums a field, up to 121,500 after the shift (the engine scales them to the light).  Green
    -- only: right for RGB and for a player that sends YCbCr
    ---------------------------------------------------------------------------
    p_cam : process(clk)
        variable v_s : signed(21 downto 0);
    begin
        if rising_edge(clk) then
            s_avq <= data_in.avid;
            if data_in.avid = '1' then cm_h <= cm_h + 1; else cm_h <= (others => '0'); end if;
            v_s := signed(resize(unsigned(data_in.g(9 downto 6)), 22));
            if s_zgo = '1' then
                cl_x <= cm_x(21 downto 4); cl_y <= cm_y(21 downto 4); cl_s <= cm_s(21 downto 4);
                cm_x <= (others => '0'); cm_y <= (others => '0'); cm_s <= (others => '0');
                cm_vl <= cm_v; cm_v <= (others => '0');
            else
                if data_in.avid = '0' and s_avq = '1' then cm_v <= cm_v + 1; end if;
                if data_in.avid = '1' and (cm_h(2 downto 0) and cm_xm) = "000" and (cm_v(0) and cm_ym) = '0' then
                    cm_s <= cm_s + v_s;
                    if cm_h < cm_hw then cm_x <= cm_x + v_s; else cm_x <= cm_x - v_s; end if;
                    if cm_v < ('0' & cm_vl(10 downto 1)) then cm_y <= cm_y + v_s; else cm_y <= cm_y - v_s; end if;
                end if;
            end if;
        end if;
    end process p_cam;

    ---------------------------------------------------------------------------
    -- [C] engine (Bishop II's).  Held at word 0 from configuration until the first field begins, then one pass a
    -- field: it parks at WAIT and the transform takes the register file.  If three fields pass without a start, the
    -- engine is put back on hold.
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
    -- [D] transform.  A product takes a 3-clock slot (ph 0 .. 2); three slots (r3) make a row; rows 0 .. 4 are the
    -- matrix rows (x, y, depth factor, facing the viewer, facing the lamp), 5 and 6 the perspective and the writes.
    -- The register file holds the coefficients in read order: m0 c m1 m2 a row; the last two rows are those of the
    -- vertex's part (front, back, neck).  A slot's operands load at ph 2 and its product is read at ph 1 two slots
    -- on: A = m0 x, B = c + m1 y + m2 z, the row = B + A and its mirror image B - A.
    ---------------------------------------------------------------------------
    p_xfa : process(xf_row, xf_r3, xf_ph, xf_i, xf_rp, xv_c)
        variable v_hi : unsigned(3 downto 0);
    begin
        case xf_rp(4 downto 2) is
            when "011"  => v_hi := to_unsigned(3, 4) + resize(xv_c, 4);
            when "100"  => v_hi := to_unsigned(6, 4) + resize(xv_c, 4);
            when others => v_hi := '0' & xf_rp(4 downto 2);
        end case;
        if xf_row = 0 and xf_r3 = 0 and xf_ph = 0 then
            xf_rfa <= to_unsigned(C_MOVA, 8) + xf_i;
        else
            xf_rfa <= "00" & v_hi & xf_rp(1 downto 0);
        end if;
    end process p_xfa;

    p_xfm : process(xf_run, xf_ph, xf_r3, xf_row, xv_x, xv_y, xv_z, rf_q, xr0, xr1, xr0m, xr1m, xrw, xrwm)
    begin
        xf_mld <= '0';
        xf_ma  <= xv_x;
        xf_mb  <= signed(rf_q(11 downto 0));
        if xf_run = '1' and xf_ph = 2 then
            if xf_row < 5 then
                xf_mld <= '1';
                case xf_r3 is
                    when "00"   => xf_ma <= xv_x;
                    when "01"   => xf_ma <= xv_y;
                    when others => xf_ma <= xv_z;
                end case;
            elsif xf_row = 5 then
                xf_mld <= '1';
                case xf_r3 is
                    when "00"   => xf_ma <= xr0(13 downto 2);  xf_mb <= xrw;
                    when "01"   => xf_ma <= xr1(13 downto 2);  xf_mb <= xrw;
                    when others => xf_ma <= xr0m(13 downto 2); xf_mb <= xrwm;
                end case;
            elsif xf_row = 6 and xf_r3 = 0 then
                xf_mld <= '1'; xf_ma <= xr1m(13 downto 2); xf_mb <= xrwm;
            end if;
        end if;
    end process p_xfm;

    p_xf : process(clk)
        variable v_v, v_vm : signed(23 downto 0);
        variable v_x, v_y  : signed(14 downto 0);
        variable v_z       : unsigned(5 downto 0);
        variable v_p       : signed(13 downto 0);
        function f_min(a, b : unsigned(5 downto 0)) return unsigned is
        begin
            if a < b then return a; else return b; end if;
        end function;
        function f_glass(a : unsigned(5 downto 0); g : std_logic) return unsigned is
        begin
            if g = '1' and a(5 downto 4) = "00" then return to_unsigned(18, 6); else return a; end if;
        end function;
    begin
        if rising_edge(clk) then
            f_go    <= '0';
            xf_wdt  <= '0';
            sr_we   <= '0';
            -- the engine starts with the vertical blanking, the transform when the engine has parked
            if s_zgo = '1' then
                if u_park = '1' and xf_run = '0' and xf_want = '0' then
                    f_go <= '1'; xf_want <= '1'; xf_wd <= (others => '0');
                elsif xf_wd = 3 then                            -- stuck for three fields: from the top
                    xf_wdt <= '1'; xf_want <= '0'; xf_wd <= (others => '0');
                else
                    xf_wd <= xf_wd + 1;
                end if;
            end if;
            if xf_run = '0' then
                if xf_want = '1' and u_park = '1' and u_go = '0' and f_go = '0' then
                    xf_want <= '0'; xf_run <= '1';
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
                if xf_row < 5 and (xf_ph = 1 or (xf_ph = 0 and xf_r3 = 1)) then xf_rp <= xf_rp + 1; end if;
                if xf_row = 0 and xf_r3 = 0 and xf_ph = 1 then
                    xv_z <= signed(bs_q(29 downto 20)) & "00";
                    xv_c <= unsigned(bs_q(31 downto 30));
                    if xf_i >= C_M0 and xf_i < C_M1 then
                        xv_x <= signed(rf_q(11 downto 0)); xv_y <= signed(rf_q(23 downto 12));
                    else
                        xv_x <= signed(bs_q(9 downto 0)) & "00"; xv_y <= signed(bs_q(19 downto 10)) & "00";
                    end if;
                    if xf_i >= C_M0 and xf_i < C_IR1 then xf_iris <= '1'; else xf_iris <= '0'; end if;
                end if;
                if xf_row < 5 and xf_r3 = 1 and xf_ph = 1 then xa_c <= signed(rf_q); end if;
                v_p := resize(m_p(23 downto 11), 14);
                if xf_ph = 1 then
                    if xf_row < 5 or (xf_row = 5 and xf_r3 /= 2) then
                        case xf_r3 is
                            when "10"   => xa_a <= m_p;
                            when "00"   => xa_b <= xa_c + m_p;
                            when others => xa_b <= xa_b + m_p;
                        end case;
                    end if;
                    if xf_row = 5 and xf_r3 = 2 then xr0  <= xr0  + v_p; end if;
                    if xf_row = 6 and xf_r3 = 0 then xr1  <= xr1  + v_p; end if;
                    if xf_row = 6 and xf_r3 = 1 then xr0m <= xr0m + v_p; end if;
                    if xf_row = 6 and xf_r3 = 2 then xr1m <= xr1m + v_p; end if;
                end if;
                if xf_ph = 2 and xf_r3 = 1 then
                    v_v  := xa_b + xa_a;
                    v_vm := xa_b - xa_a;
                    case xf_row is
                        when "001"  => xr0 <= v_v(22 downto 9); xr0m <= v_vm(22 downto 9);
                        when "010"  => xr1 <= v_v(22 downto 9); xr1m <= v_vm(22 downto 9);
                        when "011"  => xrw <= v_v(21 downto 10); xrwm <= v_vm(21 downto 10);
                        when "100"  => xf_f <= f_ramp(v_v); xf_fm <= f_ramp(v_vm);
                        when "101"  => xf_s <= f_lamp(v_v); xf_sm <= f_lamp(v_vm);
                        when others => null;
                    end case;
                end if;
                if (xf_row = 6 and xf_r3 = 2 and xf_ph = 2) or xf_row = 7 then
                    if xf_row = 6 then v_x := resize(xr0, 15); v_y := resize(xr1, 15); v_z := xf_z;
                    else v_x := resize(xr0m, 15); v_y := resize(xr1m, 15); v_z := xf_zm; end if;
                    v_x := v_x + C_CX;
                    v_y := v_y + C_CY;
                    sr_wd <= std_logic_vector(f_edge(v_x)) & std_logic_vector(f_edge(v_y)) & std_logic_vector(v_z);
                    if xf_row = 6 then
                        sr_we <= '1'; sr_wa <= '0' & xf_i;
                    else
                        if xf_i >= C_P0 then sr_we <= '1'; end if;
                        sr_wa <= '1' & xf_i;
                        if xf_i = C_NV - 1 then
                            xf_run <= '0';
                        else
                            xf_i <= xf_i + 1;
                        end if;
                        xf_ph <= "00"; xf_r3 <= "00"; xf_row <= "000"; xf_rp <= (others => '0');
                    end if;
                end if;
            end if;
            if xf_wdt = '1' then xf_run <= '0'; end if;
            -- the level: the smaller of the two facings (the irises shine by themselves), Glass lifts what is hidden
            if xf_iris = '1' then xf_m <= xf_f; xf_mm <= xf_fm;
            else xf_m <= f_min(xf_f, xf_s); xf_mm <= f_min(xf_fm, xf_sm); end if;
            xf_z <= f_glass(xf_m, s_glass); xf_zm <= f_glass(xf_mm, s_glass);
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
    -- [E] walker: one trail word at a time, 14 clocks an edge.  Vertex b of the last edge is vertex a of this one.
    ---------------------------------------------------------------------------
    p_tr : process(clk) begin if rising_edge(clk) then tr_q <= C_TRAIL(to_integer(w_i))(10 downto 0); end if; end process;

    p_walk : process(clk)
        variable v_p  : unsigned(9 downto 0);
        variable v_ln : unsigned(13 downto 0);
        variable v_sx, v_sy : signed(17 downto 0);
        variable v_zs : signed(12 downto 0);
        function f_abs(v : signed(13 downto 0)) return unsigned is
            variable r : signed(13 downto 0);
        begin
            if v(13) = '1' then r := -v; else r := v; end if;
            return unsigned(r(12 downto 0));
        end function;
    begin
        if rising_edge(clk) then
            tr_d <= tr_q;
            sr_d <= sr_q;
            -- the pulses: 32 edges apart, 32 edges a second; 8 at the head, 3 between them
            case to_integer(w_u(7 downto 3)) is
                when 0 | 1  => w_wt <= to_unsigned(8, 4);
                when 2 | 3  => w_wt <= to_unsigned(7, 4);
                when 4 | 5  => w_wt <= to_unsigned(6, 4);
                when 6 | 7  => w_wt <= to_unsigned(5, 4);
                when 8 | 9 | 10 | 11 => w_wt <= to_unsigned(4, 4);
                when 31     => w_wt <= to_unsigned(3, 4) + resize(w_u(2 downto 0), 4) - resize(w_u(2 downto 1), 4);
                when others => w_wt <= to_unsigned(3, 4);
            end case;
            if s_pulse = '0' then w_wt <= to_unsigned(8, 4); end if;

            if w_c /= 0 then w_c <= w_c + 1; end if;
            case to_integer(w_c) is
                when 0 =>
                    if p_rdy = '0' then w_c <= to_unsigned(1, 4); p_brk <= '0'; end if;
                -- 1, 2: the word comes out of the ROM
                when 3 =>
                    sr_ra <= unsigned(tr_d(8 downto 0));
                    w_st  <= tr_d(9); w_fc <= tr_d(10);
                    w_u   <= s_tm(13 downto 6) - (w_i(4 downto 0) & "000");
                    if w_i = C_NTR - 1 then w_i <= (others => '0'); w_pass <= not w_pass; else w_i <= w_i + 1; end if;
                when 4 =>                                       -- the read; never on the clock of a write
                    if sr_we = '1' then w_c <= w_c; end if;
                -- 5: out of the RAM
                when 6 =>
                    w_xa <= w_xb; w_ya <= w_yb; w_za <= w_zb;
                    w_xb <= unsigned(sr_d(31 downto 19)); w_yb <= unsigned(sr_d(18 downto 6)); w_z <= unsigned(sr_d(5 downto 0));
                when 7 =>
                    -- level x weight / 2
                    v_p := (others => '0');
                    if w_wt(3) = '1' then v_p := '0' & w_z & "000";
                    else
                        if w_wt(2) = '1' then v_p := "00" & w_z & "00"; end if;
                        if w_wt(1) = '1' then v_p := v_p + ("000" & w_z & '0'); end if;
                        if w_wt(0) = '1' then v_p := v_p + ("0000" & w_z); end if;
                    end if;
                    w_zb <= v_p(8 downto 1);
                    w_dx <= signed('0' & w_xb) - signed('0' & w_xa);
                    w_dy <= signed('0' & w_yb) - signed('0' & w_ya);
                    if w_st = '1' then p_brk <= '1'; w_c <= to_unsigned(1, 4); end if;
                when 8 =>
                    w_ax <= f_abs(w_dx); w_ay <= f_abs(w_dy);
                    if (w_za = 0 and w_zb = 0) or (w_fc = '1' and s_facet = '0') then w_hid <= '1'; else w_hid <= '0'; end if;
                when 9 =>
                    if w_ax > w_ay then w_mx <= w_ax; w_mn <= w_ay; else w_mx <= w_ay; w_mn <= w_ax; end if;
                when 10 =>                                      -- its length, within 7 %
                    w_ln <= resize(w_mx, 14) + resize(w_mn(12 downto 2), 14) + resize(w_mn(12 downto 3), 14);
                when 11 =>
                    if w_hid = '1' then                 w_o <= "000"; w_m <= "00";
                    elsif w_ln(13 downto 11) /= "000" then w_o <= "100"; w_m <= "11";
                    elsif w_ln(10) = '1' then           w_o <= "100"; w_m <= w_ln(9 downto 8);
                    elsif w_ln(9) = '1' then            w_o <= "011"; w_m <= w_ln(8 downto 7);
                    elsif w_ln(8) = '1' then            w_o <= "010"; w_m <= w_ln(7 downto 6);
                    elsif w_ln(7) = '1' then            w_o <= "001"; w_m <= w_ln(6 downto 5);
                    elsif w_ln(6) = '1' then            w_o <= "000"; w_m <= w_ln(5 downto 4);
                    else                                w_o <= "000"; w_m <= "00"; end if;
                when 12 =>
                    if w_hid = '1' then w_ta <= (others => '0'); w_tb <= (others => '0');
                    else w_ta <= f_trim(w_za, w_m); w_tb <= f_trim(w_zb, w_m); end if;
                    v_sx := shift_left(resize(w_dx, 18), 4); v_sy := shift_left(resize(w_dy, 18), 4);
                    case w_o is
                        when "000"  => p_n <= to_unsigned(16, 9);
                        when "001"  => p_n <= to_unsigned(32, 9);  v_sx := shift_right(v_sx, 1); v_sy := shift_right(v_sy, 1);
                        when "010"  => p_n <= to_unsigned(64, 9);  v_sx := shift_right(v_sx, 2); v_sy := shift_right(v_sy, 2);
                        when "011"  => p_n <= to_unsigned(128, 9); v_sx := shift_right(v_sx, 3); v_sy := shift_right(v_sy, 3);
                        when others => p_n <= to_unsigned(256, 9); v_sx := shift_right(v_sx, 4); v_sy := shift_right(v_sy, 4);
                    end case;
                    p_sx <= v_sx(15 downto 0); p_sy <= v_sy(15 downto 0);
                when 13 =>
                    w_dz <= signed('0' & w_tb) - signed('0' & w_ta);
                    p_za <= w_ta;
                    p_xs <= signed("00" & w_xa) - resize(p_sx(15 downto 4), 15);
                    p_ys <= signed("00" & w_ya) - resize(p_sy(15 downto 4), 15);
                when 14 =>
                    v_zs := shift_left(resize(w_dz, 13), 4);
                    case w_o is
                        when "000"  => p_zs <= v_zs;
                        when "001"  => p_zs <= shift_right(v_zs, 1);
                        when "010"  => p_zs <= shift_right(v_zs, 2);
                        when "011"  => p_zs <= shift_right(v_zs, 3);
                        when others => p_zs <= shift_right(v_zs, 4);
                    end case;
                    p_hid <= w_hid;
                    p_rdy <= '1';
                    w_c   <= (others => '0');
                when others => null;
            end case;
            if p_take = '1' then p_rdy <= '0'; end if;
        end if;
    end process p_walk;

    ---------------------------------------------------------------------------
    -- [F] beam: x and y simply go on from edge to edge (n steps are exactly the edge), the level starts anew
    ---------------------------------------------------------------------------
    p_beam : process(clk)
        variable v_go : boolean;
    begin
        if rising_edge(clk) then
            p_take <= '0';
            b_div  <= b_div + 1;
            case to_integer(s_fmt) is
                when 0      => b_ce <= '1';
                when 1      => b_ce <= b_div(0);
                when others => b_ce <= b_div(0) and b_div(1);
            end case;
            if b_left >= p_n then p_fit <= '1'; else p_fit <= '0'; end if;
            b_ps(0) <= w_pass;
            if w_pass = '1' and b_ps(0) = '0' then b_ps(1) <= not b_ps(1); end if;
            b_lim <= c_bud - resize(b_ps & "0000", 9);

            case b_st is
                when B_FIND =>                                  -- the next edge that has light
                    b_on <= '0';
                    if p_rdy = '1' and p_take = '0' then
                        if p_hid = '1' then
                            p_take <= '1';
                        elsif s_act = '0' then                  -- the beam moves while the output is blanked
                            p_take <= '1';
                            b_x  <= p_xs & "00000000"; b_y <= p_ys & "00000000"; b_z <= p_za & "00000000";
                            b_sx <= p_sx; b_sy <= p_sy; b_zs <= p_zs;
                            b_n  <= p_n(7 downto 0) - 1;
                            b_left <= b_lim - p_n;
                            b_st <= B_WAIT;
                        end if;
                    end if;
                    b_sc <= (others => '0');
                when B_WAIT =>
                    if s_go = '1' then b_st <= B_SETTLE; end if;
                when B_SETTLE =>
                    b_sc <= b_sc + 1;
                    if b_sc = c_set then b_st <= B_RUN; b_sc <= (others => '0'); end if;
                when B_RUN =>
                    if b_ce = '1' then
                        b_x <= b_x + resize(b_sx, 23); b_y <= b_y + resize(b_sy, 23);
                        b_sc <= b_sc + 1;
                        if b_sc(3 downto 0) = 15 then b_st <= B_DRAW; b_on <= '1'; end if;
                    end if;
                when B_DRAW =>
                    v_go := b_n /= 0 or (p_rdy = '1' and p_take = '0');      -- waits at the vertex for a late edge
                    if b_ce = '1' and v_go then
                        b_x <= b_x + resize(b_sx, 23); b_y <= b_y + resize(b_sy, 23);
                        b_z <= unsigned(signed(b_z) + resize(b_zs, 16));
                        b_n <= b_n - 1;
                        if b_n = 0 then
                            if p_brk = '0' and p_fit = '1' then
                                p_take <= '1';
                                b_sx <= p_sx; b_sy <= p_sy; b_zs <= p_zs; b_z <= p_za & "00000000";
                                b_n  <= p_n(7 downto 0) - 1;
                                b_left <= b_left - p_n;
                            else
                                b_st <= B_OUT; b_on <= '0';
                            end if;
                        end if;
                    end if;
                    b_sc <= (others => '0');
                when B_OUT =>                                   -- straight on while the light fades
                    if b_ce = '1' then
                        b_x <= b_x + resize(b_sx, 23); b_y <= b_y + resize(b_sy, 23);
                        b_sc <= b_sc + 1;
                        if b_sc(3 downto 0) = 15 then b_st <= B_FIND; end if;
                    end if;
            end case;

            o_x <= f_edge(b_x(22 downto 8));
            o_y <= f_edge(b_y(22 downto 8));
            if b_on = '1' then o_z <= b_z(15 downto 8); else o_z <= (others => '0'); end if;
        end if;
    end process p_beam;

    beam : entity work.xyb_beam
        generic map (G_ZLAG => 0)
        port map (clk => clk, sd => s_sd, cb_r => s_cbr, long => s_long, act => s_act, inj => s_inj,
                  x => o_x, y => o_y, z => o_z, o_r => q_r, o_g => q_g, o_b => q_b);
    data_out.r <= std_logic_vector(q_r) when q_av = '1' else (others => '0');
    data_out.g <= std_logic_vector(q_g) when q_av = '1' else (others => '0');
    data_out.b <= std_logic_vector(q_b) when q_av = '1' else (others => '0');
    data_out.avid <= q_av;
end architecture bishop2_xyz;
