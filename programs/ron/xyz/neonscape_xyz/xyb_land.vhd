-- XY beam programs - landscapes (Outrun XYZ, Neonscape XYZ)
-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- A picture kept as a list of strokes and drawn by the beam of an X-Y monitor: 1 V R = X, G = Y, B = Z (beam level).
-- What is drawn lies in land_pkg (written by the program's gen/ script); this file is the machine that draws it.
--
--   [B] CAMERA    the picture as 64 x 32 cells of 4 bits, stretched to its own range.  Over the ground only (from the
--                 horizon to the bottom) or over the whole screen (C_CAMGND).
--   [C] ENGINE    Bishop II's 24-bit microcoded machine: once a field it works out every vertex.  Drawn art (points of
--                 a palm, a car) lies at the end of its program ROM.
--   [D] VERTICES  1024 words: x + 4096 (14 bits, so what lies off the screen keeps its slope), y (13), level (5).
--                 With C_MESH the first 512 are 16 rows of 32; a row keeps its place in the store while it flies past,
--                 and the walker is told which place is the nearest row's (flags), so nothing is copied and nothing tears.
--   [E] WALKER    reads the run table: a run is a chain of vertices (start, stride, number of edges), the group whose
--                 gain it takes, and the height layers it is tested against and writes.  An edge is cut into
--                 16 .. 1024 steps, so that the beam goes at 4 .. 8 units a step without a division.  Many small things
--                 make one run: an edge with a dark end is left out, and so is every second edge of an 'alternate' run.
--   [F] BEAM      stroke after stroke for as long as a video line's time lasts.  There the stroke is cut, and the next
--                 line takes it up again on the same spot: the two fades lie on each other.  Between two strokes of a
--                 line the beam goes dark and moves at most 64 .. 127 units a clock (the follower): so slow that the
--                 encoder's colour path keeps Z at zero.
--   [G] SIGHT     hidden lines without a sort: while a row of the ground is drawn, the beam itself notes how high it
--                 stands in each of 128 columns (the higher of the row and all rows before it); what lies behind is
--                 lit only where it is higher.  The level is multiplied by the camera's light at the beam's place.
--                 A second pass can draw the runs mirrored about a level line (ceiling, lake), with gains of its own;
--                 all tests are made on the unmirrored picture.
--   land_pkg's constants: C_MESH (rows and lanes as above), C_SKYLAY (the layer everything behind the mesh is tested
--   against), C_LAYB (2^n height layers), C_VGAIN (where the gains lie), C_PCB (2^n words of program), C_RUNLUT (the run
--   table in logic, not in block RAM), C_MAXPASS (times a field at most), C_CAMGND, C_SHEEN (bands of light, water).
-- xyb_sync (timing), xyb_beam (soft beam) and xgl_out_matrix (output, M. Rempes) are shared by the X-Y programs.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.core_select_pkg.all;
use work.core_config_pkg.all;
use work.land_pkg.all;
use work.all;

entity xyb_land is
    port (
        clk          : in  std_logic;
        registers_in : in  t_spi_ram;
        data_in      : in  t_program_stream;
        data_out     : out t_program_stream
    );
end entity xyb_land;

architecture rtl of xyb_land is
    constant C_LAT  : integer := 24;                                    -- = processing_delay_clks
    constant C_ZLAG : integer := 14;                                    -- the beam level's way behind x and y

    attribute no_rw_check : boolean;
    attribute ram_style : string;

    -- ==== [A] timing, switches ====
    signal s_sd, s_cbr, s_act, s_go, s_zgo : std_logic;
    signal s_fmt  : unsigned(1 downto 0);
    signal s_inj  : std_logic_vector(2 downto 0);
    signal s_tick : unsigned(9 downto 0);
    signal q_av   : std_logic;
    signal s_long, s_osc : std_logic := '0';
    signal s_ota  : unsigned(15 downto 0) := (others => '0');           -- the Osc's drift

    -- ==== [B] camera ====
    signal s_avq  : std_logic := '0';
    signal c_x0, c_xc : unsigned(8 downto 0) := (others => '0');
    signal c_wd, c_xa : unsigned(10 downto 0) := (others => '0');
    signal c_col  : unsigned(5 downto 0) := (others => '0');
    signal c_in   : std_logic := '0';
    signal c_e    : std_logic_vector(0 to 4) := (others => '0');
    signal c_lh, c_ln : unsigned(10 downto 0) := (others => '0');
    signal c_ya   : unsigned(13 downto 0) := (others => '0');
    signal c_inc  : unsigned(7 downto 0) := (others => '0');
    signal c_row, c_r0 : unsigned(4 downto 0) := (others => '0');
    signal s_ox, s_oy, s_in : unsigned(7 downto 0) := (others => '0');
    signal s_f    : unsigned(11 downto 0) := (others => '0');
    signal c_c, c_v, s_cmin, s_cmax, c_lo, c_hi : unsigned(7 downto 0) := (others => '0');
    signal c_a    : unsigned(10 downto 0) := (others => '0');
    signal c_p0, c_p1, c_p2 : unsigned(9 downto 0) := (others => '0');
    signal c_s0   : unsigned(12 downto 0) := (others => '0');
    type t_cam is array (0 to 2047) of std_logic_vector(3 downto 0);
    signal cam    : t_cam := (others => (others => '0'));
    attribute ram_style of cam : signal is "block";
    attribute no_rw_check of cam : signal is true;
    signal cam_we : std_logic := '0';
    signal cam_wa, cam_ra, cb_a : unsigned(10 downto 0) := (others => '0');
    signal cam_wd, cam_q, ce_d, cb_d : std_logic_vector(3 downto 0) := (others => '0');
    signal cam_t  : std_logic_vector(0 to 2) := (others => '0');        -- whose turn it is: '1' the engine's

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
    signal u_pc   : unsigned(C_PCB - 1 downto 0) := (others => '0');
    signal u_st   : unsigned(2 downto 0) := (others => '0');            -- 0 fetch 1 decode 2 operand A 3 operand B 4 execute
    signal u_gwt  : unsigned(2 downto 0) := (others => '0');
    signal u_ir   : std_logic_vector(31 downto 0) := (others => '0');
    signal u_rom  : std_logic_vector(31 downto 0) := (others => '0');
    signal u_fa   : unsigned(C_PCB - 1 downto 0);
    signal u_wlast, u_we : std_logic := '0';
    signal u_wa   : unsigned(7 downto 0) := (others => '0');
    signal u_wd   : std_logic_vector(23 downto 0) := (others => '0');
    signal u_ctlv, u_ctlr : signed(23 downto 0) := (others => '0');
    signal u_sh, u_b : signed(23 downto 0) := (others => '0');
    signal u_shc  : unsigned(3 downto 0) := (others => '0');
    signal u_rsel : unsigned(2 downto 0) := (others => '0');
    signal u_rwr, u_cin, u_ismin, u_bltr : std_logic := '0';
    signal u_romr : signed(12 downto 0) := (others => '0');
    signal u_go, f_go, u_wdt : std_logic := '0';
    signal u_wdc  : unsigned(1 downto 0) := (others => '0');
    signal u_park : std_logic := '1';
    signal u_hold : std_logic := '1';                                   -- held at word 0 until the first field begins
    signal u_ea   : unsigned(10 downto 0) := (others => '0');           -- LDM's address
    signal qs_ang : unsigned(9 downto 0) := (others => '0');
    signal qs_q   : std_logic_vector(11 downto 0) := (others => '0');
    signal qs_d   : unsigned(11 downto 0) := (others => '0');
    signal qs_n1, qs_n2 : std_logic := '0';
    signal u_art  : std_logic := '0';                                   -- the program ROM's port reads art
    type t_st is array (0 to 511) of std_logic_vector(7 downto 0);
    signal st_ram : t_st := (others => (others => '0'));
    attribute ram_style of st_ram : signal is "block";
    attribute no_rw_check of st_ram : signal is true;
    signal st_we  : std_logic := '0';
    signal st_wa  : unsigned(8 downto 0) := (others => '0');
    signal st_wd, st_q, st_d : std_logic_vector(7 downto 0) := (others => '0');
    -- multiplier: signed 12 x 12, a nibble of the second operand a clock
    signal m_eng  : std_logic := '0';
    signal m_a    : signed(11 downto 0) := (others => '0');
    signal m_bs   : std_logic_vector(11 downto 0) := (others => '0');
    signal m_k, m_ppk : unsigned(1 downto 0) := "11";
    signal m_pp   : signed(16 downto 0) := (others => '0');
    signal m_acc  : signed(24 downto 0) := (others => '0');
    signal m_rdy  : std_logic := '0';
    signal m_p    : signed(23 downto 0);
    -- the engine's outputs
    signal u_va   : unsigned(9 downto 0) := (others => '0');
    signal u_vx   : unsigned(13 downto 0) := (others => '0');
    signal u_vy   : unsigned(12 downto 0) := (others => '0');
    signal u_vz   : std_logic_vector(4 downto 0) := (others => '0');
    signal k_axis : unsigned(13 downto 0) := to_unsigned(8192, 14);     -- twice the horizon's y
    signal k_mir  : std_logic := '0';                                   -- draw the mirrored pass
    signal k_s0   : unsigned(3 downto 0) := (others => '0');            -- the place of the nearest row
    signal k_ck   : unsigned(5 downto 0) := (others => '0');            -- how much light the camera takes away
    signal k_clo  : unsigned(7 downto 0) := (others => '0');
    signal k_crg  : unsigned(4 downto 0) := (others => '0');
    signal k_shn  : unsigned(10 downto 0) := (others => '0');           -- the sheen's phase
    signal k_shd  : unsigned(7 downto 0) := (others => '0');            -- the light it takes away between its bands
    signal k_wob  : std_logic := '0';                                   -- the mirrored pass is a reflection in water
    signal k_l1   : std_logic := '0';                                   -- there is a layer 1
    signal k_l2   : unsigned(1 downto 0) := (others => '0');            -- the layer behind which the sky lies, 0 none

    -- ==== [D] vertices ====
    type t_sr is array (0 to 1023) of std_logic_vector(31 downto 0);
    signal sr_ram : t_sr := (others => (others => '0'));
    attribute ram_style of sr_ram : signal is "block";
    attribute no_rw_check of sr_ram : signal is true;
    signal sr_we  : std_logic := '0';
    signal sr_ra  : unsigned(9 downto 0) := (others => '0');
    signal sr_q, sr_d : std_logic_vector(31 downto 0) := (others => '0');

    -- ==== [E] walker ====
    signal w_c    : unsigned(4 downto 0) := (others => '0');
    signal w_i    : unsigned(7 downto 0) := (others => '0');            -- the run
    signal w_mir  : std_logic := '0';                                   -- the mirrored pass
    signal ru_q, ru_d : std_logic_vector(31 downto 0) := (others => '0');
    signal w_ix   : unsigned(9 downto 0) := (others => '0');            -- the next vertex
    signal w_n    : unsigned(5 downto 0) := (others => '0');            -- edges to come
    signal w_s0   : unsigned(3 downto 0) := (others => '0');
    signal w_first, w_hid, w_wre, w_odd : std_logic := '0';             -- w_odd: every second edge
    signal w_ps   : unsigned(2 downto 0) := (others => '0');            -- passes in this field
    signal w_g    : unsigned(3 downto 0) := (others => '0');
    signal w_ra, w_rb, w_rn : unsigned(4 downto 0) := (others => '0');  -- the rows of vertex a, b, the nearer one
    signal w_xa, w_xb : unsigned(13 downto 0) := (others => '0');
    signal w_ya, w_yb : unsigned(12 downto 0) := (others => '0');
    signal w_l    : unsigned(4 downto 0) := (others => '0');
    signal w_za, w_zb : unsigned(7 downto 0) := (others => '0');
    signal w_fa, w_fb : std_logic_vector(3 downto 0) := (others => '0');    -- off the left, right, top, bottom
    signal w_dx, w_dy : signed(14 downto 0) := (others => '0');
    signal w_ax, w_ay, w_mx, w_mn : unsigned(13 downto 0) := (others => '0');
    signal w_ln   : unsigned(14 downto 0) := (others => '0');
    signal w_o    : unsigned(2 downto 0) := (others => '0');            -- 16 x 2^o steps
    signal w_m    : unsigned(1 downto 0) := (others => '0');
    signal w_ta, w_tb : unsigned(7 downto 0) := (others => '0');
    signal w_dz   : signed(8 downto 0) := (others => '0');
    -- the edge, ready for the beam
    signal p_rdy, p_brk, p_take : std_logic := '0';
    signal p_sx, p_sy : signed(15 downto 0) := (others => '0');         -- a step, 8 fraction bits
    signal p_xs   : unsigned(13 downto 0) := (others => '0');
    signal p_ys   : unsigned(12 downto 0) := (others => '0');
    signal p_za   : unsigned(7 downto 0) := (others => '0');
    signal p_zs   : signed(12 downto 0) := (others => '0');
    signal p_n    : unsigned(9 downto 0) := (others => '0');
    signal p_rd, p_wr : unsigned(3 downto 0) := (others => '0');        -- height layers: read, written
    signal p_rn, p_we, p_lt, p_mir : std_logic := '0';                  -- no test; writes; takes the camera's light; mirrored

    -- ==== [F] beam ====
    type t_bst is (B_FIND, B_LOAD, B_BACK, B_SLEW, B_RUN, B_DRAW, B_OUT);
    signal b_st   : t_bst := B_FIND;
    signal b_div  : unsigned(1 downto 0) := (others => '0');
    signal b_ce, b_ld, b_bk : std_logic := '0';
    signal b_sc   : unsigned(4 downto 0) := (others => '0');
    signal t_l    : unsigned(10 downto 0) := (others => '0');           -- the line's time, clocks from s_go on
    signal c_set  : unsigned(7 downto 0) := (others => '1');            -- when its analog levels have settled
    signal c_end, t_end, t_last : unsigned(6 downto 0) := (others => '0');       -- in 16 clocks: its last lit step; its last start
    signal t_set, t_rm, t_ov : std_logic := '0';                        -- settled; room for another stroke; time over
    signal b_ps   : unsigned(1 downto 0) := (others => '0');            -- moves the joints about
    signal b_n    : unsigned(9 downto 0) := (others => '0');
    signal b_n0, b_res : std_logic := '0';                              -- last step of the edge; edge not finished
    signal b_x    : signed(23 downto 0) := (others => '0');             -- 4096 on, 8 fraction bits
    signal b_y    : signed(22 downto 0) := (others => '0');
    signal b_sx, b_sy : signed(15 downto 0) := (others => '0');
    signal b_z    : unsigned(15 downto 0) := (others => '0');
    signal b_zs   : signed(12 downto 0) := (others => '0');
    signal b_rd, b_wr : unsigned(3 downto 0) := (others => '0');
    signal b_rn, b_we, b_lt, b_mir : std_logic := '0';
    signal b_on   : std_logic := '0';

    -- ==== [G] sight and light ====
    type t_hl is array (0 to 128 * 2 ** C_LAYB - 1) of std_logic_vector(7 downto 0);
    signal hl_ram : t_hl := (others => (others => '1'));
    attribute ram_style of hl_ram : signal is "block";
    attribute no_rw_check of hl_ram : signal is true;
    signal hl_we  : std_logic := '0';
    signal hl_ra  : unsigned(C_LAYB + 6 downto 0);
    signal hl_wa  : unsigned(C_LAYB + 6 downto 0) := (others => '0');
    signal hl_wd, hl_q, hl_d : std_logic_vector(7 downto 0) := (others => '0');
    signal v_x, v_y, o_x, o_y : unsigned(12 downto 0) := (others => '0');
    signal d_x, d_y : unsigned(12 downto 0) := (others => '0');         -- the follower: where the beam is sent
    signal d_nx, d_ny : std_logic := '0';                               -- it is there
    signal v_ym   : signed(14 downto 0) := (others => '0');
    signal v_q2, v_q3, v_c2, v_c3 : unsigned(7 downto 0) := (others => '0');
    signal v_on, v_xw2, v_xw3, v_yw3, v_vis : std_logic := '0';
    signal v_o2, v_o3 : std_logic := '0';
    signal z_g    : std_logic_vector(5 to C_ZLAG + 1) := (others => '0');
    signal z_t    : unsigned(3 downto 0) := (others => '0');
    signal z_ct   : unsigned(9 downto 0) := (others => '0');
    signal z_w    : unsigned(7 downto 0) := (others => '1');
    signal z_ph   : unsigned(10 downto 0) := (others => '0');
    signal z_sd   : unsigned(7 downto 0) := (others => '0');
    signal v_wob  : signed(7 downto 0) := (others => '0');
    signal z_lv   : unsigned(7 downto 0) := (others => '0');
    signal z_n    : unsigned(2 downto 0) := (others => '0');
    signal zb_h, zb_l, zb_m, z_v, z_o : unsigned(7 downto 0) := (others => '0');
    signal q_r, q_g, q_b : unsigned(9 downto 0);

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
    -- a triangle, 0 .. 127
    function f_tri7(v : unsigned(7 downto 0)) return unsigned is
    begin
        if v(7) = '1' then return not v(6 downto 0); else return v(6 downto 0); end if;
    end function;
begin

    ---------------------------------------------------------------------------
    -- [A] timing.  Of a line's active part the beam may use what lies between c_set (the levels have settled) and c_end
    ---------------------------------------------------------------------------
    sync : entity work.xyb_sync
        generic map (G_LAT => C_LAT, G_HDMI => C_ENABLE_HDMI)
        port map (clk => clk, tid => registers_in(8)(3 downto 0), swap => registers_in(6)(0),
                  hsync_n => data_in.hsync_n, vsync_n => data_in.vsync_n, avid => data_in.avid, field_n => data_in.field_n,
                  q_hsync_n => data_out.hsync_n, q_vsync_n => data_out.vsync_n, q_avid => q_av, q_field_n => data_out.field_n,
                  act => s_act, inj => s_inj, sd => s_sd, cb_r => s_cbr, fmt => s_fmt, go => s_go,
                  zone => open, zgo => s_zgo, tick => s_tick);

    p_ctrl : process(clk)
    begin
        if rising_edge(clk) then
            s_long <= s_fmt(0) or s_fmt(1);
            case to_integer(s_fmt) is                           -- of 720, 1280, 1920 clocks; a step is 1, 2, 4
                when 0      => c_set <= to_unsigned(128, 8); c_end <= to_unsigned(640 / 16, 7);
                when 1      => c_set <= to_unsigned(200, 8); c_end <= to_unsigned(1168 / 16, 7);
                when others => c_set <= to_unsigned(200, 8); c_end <= to_unsigned(1792 / 16, 7);
            end case;
            if s_zgo = '1' then
                s_ota <= s_ota + resize(s_tick, 16);
                s_osc <= registers_in(6)(4);
            end if;
        end if;
    end process p_ctrl;

    ---------------------------------------------------------------------------
    -- [B] camera (green only: right for RGB and for a player that sends YCbCr) or the Osc's drifting diamonds, one-pole
    -- smoothed along the line; a cell's last line stays.  Rows and columns are counted by running remainders.
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_xa : unsigned(10 downto 0);
        variable v_ya : unsigned(13 downto 0);
        variable v_d  : signed(12 downto 0);
        variable v_g  : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            if C_CAMGND then                                    -- the whole picture lies on the ground
                c_x0 <= (others => '0');
                case to_integer(s_fmt) is
                    when 0      => c_wd <= to_unsigned(720, 11);
                    when 1      => c_wd <= to_unsigned(1280, 11);
                    when others => c_wd <= to_unsigned(1920, 11);
                end case;
                c_r0  <= k_axis(13 downto 9);
                c_inc <= to_unsigned(232, 8) - k_axis(13 downto 6);
            else                                                -- its middle fills the lit part of the screen
                case to_integer(s_fmt) is
                    when 0      => c_x0 <= to_unsigned(28, 9);  c_wd <= to_unsigned(664, 11);
                    when 1      => c_x0 <= to_unsigned(197, 9); c_wd <= to_unsigned(886, 11);
                    when others => c_x0 <= to_unsigned(295, 9); c_wd <= to_unsigned(1329, 11);
                end case;
                c_r0  <= to_unsigned(3, 5);
                c_inc <= to_unsigned(208, 8);
            end if;
            s_avq <= data_in.avid;
            c_e <= '0' & c_e(0 to 3);
            -- 64 columns
            if data_in.avid = '0' then
                c_xc <= (others => '0'); c_xa <= (others => '0'); c_col <= (others => '0'); c_in <= '1';
            elsif c_xc /= c_x0 then
                c_xc <= c_xc + 1;
            elsif c_in = '1' then
                v_xa := c_xa + 64;
                if v_xa >= c_wd then
                    c_xa <= v_xa - c_wd;
                    c_e(0) <= '1';
                    c_col <= c_col + 1;
                    if c_col = 63 then c_in <= '0'; end if;
                else
                    c_xa <= v_xa;
                end if;
            end if;
            -- the rows from c_r0 on, c_inc / 8 of them
            if s_zgo = '1' then
                c_lh <= c_ln; c_ln <= (others => '0'); c_ya <= (others => '0'); c_row <= c_r0;
            elsif data_in.avid = '0' and s_avq = '1' then
                c_ln <= c_ln + 1;
                v_ya := c_ya + resize(c_inc, 14);
                if v_ya >= c_lh & "000" then
                    c_ya <= v_ya - (c_lh & "000");
                    if c_row /= 31 then c_row <= c_row + 1; end if;
                else
                    c_ya <= v_ya;
                end if;
            end if;
            -- the sample
            s_ox <= (c_col(4 downto 0) & "000") + s_ota(14 downto 7);
            s_oy <= (c_row(3 downto 0) & "0000") + s_ota(15 downto 8);
            if s_osc = '1' then
                s_in <= resize(f_tri7(s_ox), 8) + resize(f_tri7(s_oy), 8);
            else
                s_in <= unsigned(data_in.g(9 downto 2));
            end if;
            v_d := signed(resize(s_in & "0000", 13)) - signed(resize(s_f, 13));
            if s_long = '1' then v_d := shift_right(v_d, 3); else v_d := shift_right(v_d, 2); end if;
            s_f <= unsigned(signed(s_f) + v_d(11 downto 0));
            -- a cell's end: its level, the field's range, then (level - lo) x gain, 0 .. 15
            if c_e(0) = '1' then c_c <= s_f(11 downto 4); c_a <= c_row & (c_col - 1); end if;
            if s_zgo = '1' then
                c_lo <= s_cmin; c_hi <= s_cmax;
                s_cmin <= (others => '1'); s_cmax <= (others => '0');
            elsif c_e(1) = '1' then
                if c_c < s_cmin then s_cmin <= c_c; end if;
                if c_c > s_cmax then s_cmax <= c_c; end if;
            end if;
            if c_c > k_clo then c_v <= c_c - k_clo; else c_v <= (others => '0'); end if;
            c_p0 <= (others => '0'); c_p1 <= (others => '0'); c_p2 <= (others => '0');
            case k_crg(1 downto 0) is
                when "01"   => c_p0 <= resize(c_v, 10);
                when "10"   => c_p0 <= shift_left(resize(c_v, 10), 1);
                when "11"   => c_p0 <= resize(c_v, 10) + shift_left(resize(c_v, 10), 1);
                when others => null;
            end case;
            case k_crg(3 downto 2) is
                when "01"   => c_p1 <= resize(c_v, 10);
                when "10"   => c_p1 <= shift_left(resize(c_v, 10), 1);
                when "11"   => c_p1 <= resize(c_v, 10) + shift_left(resize(c_v, 10), 1);
                when others => null;
            end case;
            if k_crg(4) = '1' then c_p2 <= resize(c_v, 10); end if;
            c_s0 <= resize(c_p0, 13) + shift_left(resize(c_p1, 13), 2);
            cam_we <= c_e(4);
            cam_wa <= c_a;
            v_g := c_s0(12 downto 6) + c_p2(8 downto 2);
            if v_g > 15 then cam_wd <= "1111"; else cam_wd <= std_logic_vector(v_g(3 downto 0)); end if;
        end if;
    end process p_src;

    -- the store's read port serves the beam and the engine by turns
    p_cam : process(clk)
    begin
        if rising_edge(clk) then
            if cam_we = '1' then cam(to_integer(cam_wa)) <= cam_wd; end if;
            cam_q <= cam(to_integer(cam_ra));
        end if;
    end process p_cam;
    p_camp : process(clk)
    begin
        if rising_edge(clk) then
            cam_t <= (not cam_t(0)) & cam_t(0 to 1);
            if cam_t(0) = '1' then cam_ra <= u_ea; else cam_ra <= cb_a; end if;
            if cam_t(2) = '1' then ce_d <= cam_q; else cb_d <= cam_q; end if;
        end if;
    end process p_camp;

    ---------------------------------------------------------------------------
    -- [C] engine.  Held at word 0 from configuration until the first field begins, then one pass a field from the
    -- start of the vertical blanking; it parks at WAIT.  If it is still at it after three fields, it is put back on hold.
    ---------------------------------------------------------------------------
    p_go : process(clk)
    begin
        if rising_edge(clk) then
            f_go  <= '0';
            u_wdt <= '0';
            if s_zgo = '1' then
                if u_park = '1' then
                    f_go <= '1'; u_wdc <= (others => '0');
                elsif u_wdc = 3 then
                    u_wdt <= '1'; u_wdc <= (others => '0');
                else
                    u_wdc <= u_wdc + 1;
                end if;
            end if;
        end if;
    end process p_go;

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
            st_we <= '0';
            sr_we <= '0';
            u_art <= '0';
            if sr_we = '1' then u_va <= u_va + 1; end if;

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
                            when 25 =>             -- DJNZ: A - 1
                                u_b <= (others => '1');   u_cin <= '0';
                            when others =>
                                u_b <= signed(rf_q);      u_cin <= '0';
                        end case;
                        if v_op2 = 15 then u_ismin <= '1'; else u_ismin <= '0'; end if;
                        u_ctlr <= u_ctlv;
                        case v_op2 is
                            when 1 | 4 | 5    => u_rsel <= "000"; u_rwr <= '1';   -- MOV SHR SHL
                            when 2 | 3 | 25   => u_rsel <= "001"; u_rwr <= '1';   -- ADD SUB DJNZ
                            when 6            => u_rsel <= "010"; u_rwr <= '1';   -- AND
                            when 7            => u_rsel <= "011"; u_rwr <= '1';   -- LDI
                            when 9            => u_rsel <= "100"; u_rwr <= '1';   -- MRD
                            when 11 | 14      => u_rsel <= "101"; u_rwr <= '1';   -- SIN LDM
                            when 15 | 16      => u_rsel <= "110"; u_rwr <= '1';   -- MIN MAX
                            when 12 | 27      => u_rsel <= "111"; u_rwr <= '1';   -- CTL JAL
                            when others       => u_rsel <= "000"; u_rwr <= '0';
                        end case;
                        u_shc <= unsigned(u_ir(6 downto 3));
                        u_wa  <= unsigned(u_ir(26 downto 19));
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
                                case u_ir(1 downto 0) is
                                    when "00"   => v_r := m_p;
                                    when "01"   => v_r := resize(m_p(23 downto 11), 24);
                                    when "10"   => v_r := resize(m_p(23 downto 5), 24);
                                    when others => v_r := resize(m_p(23 downto 8), 24);
                                end case;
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
                            when 13 =>                     -- OUT
                                case to_integer(unsigned(u_ir(22 downto 19))) is
                                    when 0 => u_va <= unsigned(u_sh(9 downto 0));
                                    when 1 => u_vz <= std_logic_vector(u_sh(4 downto 0));
                                    when 3 => u_vz <= std_logic_vector(u_sh(4 downto 0)); sr_we <= '1';
                                    when 4 => k_axis <= unsigned(u_sh(13 downto 0));
                                    when 5 => k_mir <= u_sh(0); k_s0 <= unsigned(u_sh(4 downto 1));
                                    when 6 => k_ck  <= unsigned(u_sh(5 downto 0));
                                    when 7 => k_clo <= unsigned(u_sh(7 downto 0)); k_crg <= unsigned(u_sh(12 downto 8));
                                    when 8 => k_shn <= unsigned(u_sh(10 downto 0));
                                    when 9 => k_shd <= unsigned(u_sh(7 downto 0)); k_wob <= u_sh(8);
                                    when others => k_l2 <= unsigned(u_sh(1 downto 0)); k_l1 <= u_sh(2);
                                end case;
                            when 24 =>                     -- VTX
                                if u_ir(0) = '1' then
                                    if u_sh(23) = '1' then u_vx <= (others => '0');
                                    elsif u_sh(22 downto 14) /= "000000000" then u_vx <= (others => '1');
                                    else u_vx <= unsigned(u_sh(13 downto 0)); end if;
                                end if;
                                if u_ir(1) = '1' then
                                    if u_b(23) = '1' then u_vy <= (others => '0');
                                    elsif u_b(22 downto 13) /= "0000000000" then u_vy <= (others => '1');
                                    else u_vy <= unsigned(u_b(12 downto 0)); end if;
                                end if;
                                sr_we <= u_ir(2);
                            when 22 =>                     -- STS
                                st_we <= '1';
                                st_wa <= unsigned(u_b(8 downto 0));
                                st_wd <= std_logic_vector(u_sh(7 downto 0));
                            when 15 | 16 =>                -- MIN / MAX: compare, then select
                                if u_gwt = 0 then
                                    u_bltr <= v_blt;
                                    u_gwt  <= "001";
                                    v_stl  := true;
                                else
                                    u_gwt <= (others => '0');
                                end if;
                            when 11 | 14 =>                -- reads: 0 address, 1 the RAM, 2 into fabric, 3 the result
                                if u_gwt = 0 then
                                    qs_ang <= unsigned(u_sh(9 downto 0));
                                    u_ea   <= unsigned(v_sum(10 downto 0));
                                    if v_op = 14 and u_ir(2) = '0' and u_ir(1 downto 0) /= "11" then u_art <= '1'; end if;
                                end if;
                                if v_op = 11 then
                                    if qs_n2 = '1' then u_romr <= -signed(resize(qs_d, 13));
                                    else u_romr <= signed(resize(qs_d, 13)); end if;
                                else
                                    case u_ir(2 downto 0) is
                                        -- art: on this clock only, the ROM's next word is the next instruction
                                        when "000"  => if u_gwt = 2 then u_romr <= resize(signed(u_rom(9 downto 0)), 13); end if;
                                        when "001"  => if u_gwt = 2 then u_romr <= resize(signed(u_rom(19 downto 10)), 13); end if;
                                        when "010"  => if u_gwt = 2 then u_romr <= "0" & signed(u_rom(31 downto 20)); end if;
                                        when "011"  => u_romr <= "000000000" & signed(ce_d);
                                        when others => u_romr <= "00000" & signed(st_d);
                                    end case;
                                end if;
                                -- the camera's store may make it wait for its turn
                                if u_gwt = 6 or (u_gwt = 4 and (v_op = 11 or u_ir(2 downto 0) /= "011")) then
                                    u_gwt <= (others => '0');
                                else
                                    u_gwt <= u_gwt + 1;
                                    v_stl := true;
                                end if;
                            when 21 =>                     -- WAIT
                                if u_go = '1' then
                                    u_go   <= '0';
                                    u_park <= '0';
                                else
                                    u_park <= '1';
                                    v_stl  := true;
                                end if;
                            when 17 | 27 => v_jmp := true;
                            when 18 => v_jmp := u_sh /= 0;
                            when 26 => v_jmp := u_sh = 0;
                            when 25 => v_jmp := u_sh(23 downto 1) /= 0;
                            when 19 => v_jmp := v_blt = '1';
                            when 20 => v_jmp := v_blt = '0';
                            when 23 => v_jmp := true;
                            when others => null;
                        end case;

                        if v_stl then
                            u_st <= "100";
                        elsif v_jmp then
                            u_st <= "000";
                            case v_op is
                                when 19 | 20 => u_pc <= resize(unsigned(u_ir(25 downto 19)) & unsigned(u_ir(2 downto 0)), C_PCB);
                                when 23      => u_pc <= unsigned(u_sh(C_PCB - 1 downto 0));
                                when others  => u_pc <= unsigned(u_ir(C_PCB - 1 downto 0));
                            end case;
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
            if u_wdt = '1' then u_hold <= '1'; end if;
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
        signed(resize(s_tick, 24))                    when 8,
        signed(resize(c_hi, 24))                      when 9,
        signed(resize(c_lo, 24))                      when 10,
        signed(resize(u_pc + 1, 24))                  when 11,
        (others => '0')                               when others;

    u_fa <= u_ea(C_PCB - 1 downto 0) when u_art = '1' else u_pc + 1 when u_st = "100" else u_pc;
    p_urom : process(clk)
    begin
        if rising_edge(clk) then
            u_rom <= C_UCODE(to_integer(u_fa));
        end if;
    end process p_urom;

    rf_ra <= unsigned(u_rom(18 downto 11)) when u_st = "001" else unsigned(u_ir(10 downto 3));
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
    p_stram : process(clk)
    begin
        if rising_edge(clk) then
            if st_we = '1' then st_ram(to_integer(st_wa)) <= st_wd; end if;
            st_q <= st_ram(to_integer(u_ea(8 downto 0)));
        end if;
    end process p_stram;
    p_std : process(clk) begin if rising_edge(clk) then st_d <= st_q; end if; end process;

    p_mul : process(clk)
        variable v_n   : signed(4 downto 0);
        variable v_sg  : std_logic;
        variable v_pp8 : signed(24 downto 0);
    begin
        if rising_edge(clk) then
            if m_eng = '1' then
                m_a <= u_sh(11 downto 0); m_bs <= std_logic_vector(u_b(11 downto 0)); m_k <= "00"; m_rdy <= '0';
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
    -- [D] vertices
    ---------------------------------------------------------------------------
    p_sr : process(clk)
    begin
        if rising_edge(clk) then
            if sr_we = '1' then sr_ram(to_integer(u_va)) <= std_logic_vector(u_vx) & std_logic_vector(u_vy) & u_vz; end if;
            sr_q <= sr_ram(to_integer(sr_ra));
        end if;
    end process p_sr;

    ---------------------------------------------------------------------------
    -- [E] walker: 12 clocks an edge, 7 clocks more for a run.  Vertex b of the last edge is vertex a of this one.
    -- p_brk: the beam has to end its stroke, what comes next does not join on.  After C_MAXPASS passes it rests until the
    -- next field, so that a scene of few lines is not brighter than one of many.
    ---------------------------------------------------------------------------
    g_ru : if not C_RUNLUT generate
        p_ru : process(clk) begin if rising_edge(clk) then ru_q <= C_RUNS(to_integer(w_i)); end if; end process;
    end generate;
    g_rl : if C_RUNLUT generate
        p_ru : process(clk)
            variable v : std_logic_vector(31 downto 0);
        begin
            if rising_edge(clk) then
                v := (others => '0');
                for i in 0 to C_NRUN - 1 loop
                    if w_i(5 downto 0) = i then v := v or C_RUNS(i); end if;
                end loop;
                ru_q <= v;
            end if;
        end process;
    end generate;

    p_walk : process(clk)
        variable v_p  : unsigned(7 downto 0);
        variable v_sx, v_sy : signed(18 downto 0);
        variable v_zs : signed(12 downto 0);
        variable v_st : unsigned(9 downto 0);
        variable v_ph : unsigned(3 downto 0);
        function f_abs(v : signed(14 downto 0)) return unsigned is
            variable r : signed(14 downto 0);
        begin
            if v(14) = '1' then r := -v; else r := v; end if;
            return unsigned(r(13 downto 0));
        end function;
    begin
        if rising_edge(clk) then
            ru_d <= ru_q;
            sr_d <= sr_q;
            w_c  <= w_c + 1;
            if C_MESH then
                w_wre <= ru_d(24) and not ru_d(25);
            else
                w_wre <= ru_d(30);
            end if;
            case to_integer(w_c) is
                when 0 | 1 | 4 | 9 => null;                      -- a word comes out of the ROM, a vertex out of the RAM
                when 2 =>
                    w_ix <= unsigned(ru_d(9 downto 0));
                    w_n  <= unsigned(ru_d(17 downto 12));
                    w_first <= '1';
                    w_s0 <= k_s0;
                    w_odd <= '0';
                    sr_ra <= to_unsigned(C_VGAIN / 32, 5) & w_mir & unsigned(ru_d(21 downto 18));
                when 3 =>                                       -- the read; never on the clock of a write
                    if sr_we = '1' then w_c <= w_c; end if;
                when 5 =>
                    w_g <= unsigned(sr_d(3 downto 0));
                when 6 =>
                    if w_g = 0 and (w_wre = '0' or not C_MESH) then w_c <= to_unsigned(20, 5); end if;
                when 7 =>
                    v_ph := w_ix(8 downto 5);
                    if C_MESH and w_ix(9) = '0' then v_ph := v_ph + w_s0; end if;
                    sr_ra <= w_ix(9) & v_ph & w_ix(4 downto 0);
                    w_ra  <= w_rb;
                    w_rb  <= w_ix(9 downto 5);
                    v_st  := (0 => not ru_d(11), 5 => ru_d(11) or ru_d(10), others => ru_d(10));
                    if ru_d(11) = '1' then v_st(4 downto 0) := "00000"; end if;
                    w_ix  <= w_ix + v_st;
                when 8 =>
                    if sr_we = '1' then w_c <= w_c; end if;
                when 10 =>
                    w_xa <= w_xb; w_ya <= w_yb; w_za <= w_zb; w_fa <= w_fb;
                    w_xb <= unsigned(sr_d(31 downto 18)); w_yb <= unsigned(sr_d(17 downto 5)); w_l <= unsigned(sr_d(4 downto 0));
                when 11 =>
                    -- level x gain (0 .. 8)
                    if w_g(3) = '1' then v_p := w_l & "000";
                    else
                        v_p := (others => '0');
                        if w_g(2) = '1' then v_p := '0' & w_l & "00"; end if;
                        if w_g(1) = '1' then v_p := v_p + ("00" & w_l & '0'); end if;
                        if w_g(0) = '1' then v_p := v_p + ("000" & w_l); end if;
                    end if;
                    w_zb <= v_p;
                    w_dx <= signed('0' & w_xb) - signed('0' & w_xa);
                    w_dy <= signed("00" & w_yb) - signed("00" & w_ya);
                    w_fb <= (others => '0');
                    if w_xb(13 downto 12) = "00" then w_fb(0) <= '1'; end if;
                    if w_xb(13 downto 12) = "11" then w_fb(1) <= '1'; end if;
                    if w_yb(12 downto 8) < 3 then w_fb(2) <= '1'; end if;
                    if w_yb(12 downto 8) > 28 then w_fb(3) <= '1'; end if;
                    if ru_d(10) = '0' then w_rn <= w_ra; else w_rn <= w_rb; end if;
                when 12 =>
                    w_ax <= f_abs(w_dx); w_ay <= f_abs(w_dy);
                    -- not to be seen: off one side; or, unless it writes a layer, above or below, dark at one end, or the
                    -- second one of an alternate run
                    w_hid <= '0';
                    if (w_fa(1 downto 0) and w_fb(1 downto 0)) /= "00" then w_hid <= '1'; end if;
                    if w_wre = '0' then
                        if w_mir = '0' and (w_fa(3 downto 2) and w_fb(3 downto 2)) /= "00" then w_hid <= '1'; end if;
                        if w_za = 0 or w_zb = 0 or (w_odd = '1' and ru_d(22) = '1') then w_hid <= '1'; end if;
                    end if;
                    w_first <= '0';
                    if w_first = '1' then w_c <= to_unsigned(7, 5); else w_odd <= not w_odd; end if;
                when 13 =>
                    if w_ax > w_ay then w_mx <= w_ax; w_mn <= w_ay; else w_mx <= w_ay; w_mn <= w_ax; end if;
                    if w_hid = '1' then
                        p_brk <= '1';
                        w_n   <= w_n - 1;
                        if w_n = 0 then w_c <= to_unsigned(20, 5); else w_c <= to_unsigned(7, 5); end if;
                    end if;
                when 14 =>                                      -- its length, within 7 %
                    w_ln <= resize(w_mx, 15) + resize(w_mn(13 downto 2), 15) + resize(w_mn(13 downto 3), 15);
                when 15 =>
                    if w_ln(14 downto 13) /= "00" then w_o <= "110"; w_m <= "11";
                    elsif w_ln(12) = '1' then          w_o <= "110"; w_m <= w_ln(11 downto 10);
                    elsif w_ln(11) = '1' then          w_o <= "101"; w_m <= w_ln(10 downto 9);
                    elsif w_ln(10) = '1' then          w_o <= "100"; w_m <= w_ln(9 downto 8);
                    elsif w_ln(9) = '1' then           w_o <= "011"; w_m <= w_ln(8 downto 7);
                    elsif w_ln(8) = '1' then           w_o <= "010"; w_m <= w_ln(7 downto 6);
                    elsif w_ln(7) = '1' then           w_o <= "001"; w_m <= w_ln(6 downto 5);
                    elsif w_ln(6) = '1' then           w_o <= "000"; w_m <= w_ln(5 downto 4);
                    else                               w_o <= "000"; w_m <= "00"; end if;
                when 16 =>
                    w_ta <= f_trim(w_za, w_m); w_tb <= f_trim(w_zb, w_m);
                    v_sx := shift_left(resize(w_dx, 19), 4); v_sy := shift_left(resize(w_dy, 19), 4);
                    case w_o is
                        when "000"  => p_n <= to_unsigned(15, 10);
                        when "001"  => p_n <= to_unsigned(31, 10);   v_sx := shift_right(v_sx, 1); v_sy := shift_right(v_sy, 1);
                        when "010"  => p_n <= to_unsigned(63, 10);   v_sx := shift_right(v_sx, 2); v_sy := shift_right(v_sy, 2);
                        when "011"  => p_n <= to_unsigned(127, 10);  v_sx := shift_right(v_sx, 3); v_sy := shift_right(v_sy, 3);
                        when "100"  => p_n <= to_unsigned(255, 10);  v_sx := shift_right(v_sx, 4); v_sy := shift_right(v_sy, 4);
                        when "101"  => p_n <= to_unsigned(511, 10);  v_sx := shift_right(v_sx, 5); v_sy := shift_right(v_sy, 5);
                        when others => p_n <= to_unsigned(1023, 10); v_sx := shift_right(v_sx, 6); v_sy := shift_right(v_sy, 6);
                    end case;
                    p_sx <= v_sx(15 downto 0); p_sy <= v_sy(15 downto 0);
                when 17 =>
                    w_dz  <= signed('0' & w_tb) - signed('0' & w_ta);
                    p_za  <= w_ta;
                    p_xs  <= w_xa; p_ys <= w_ya;
                    p_lt  <= ru_d(23);
                    p_mir <= w_mir;
                    p_we  <= w_wre;
                    if w_ax = 0 then p_we <= '0'; end if;       -- straight up or down: it would lower what it runs into
                    if C_MESH then
                        if ru_d(25 downto 24) = "11" then       -- what stands behind the ground
                            p_rd <= to_unsigned(C_SKYLAY, 4); p_rn <= '0';
                        elsif ru_d(24) = '1' then               -- a row: against the one before it
                            p_rd <= w_rb(3 downto 0) - 1;
                            if w_rb(3 downto 0) = 0 then p_rn <= '1'; else p_rn <= '0'; end if;
                        else                                    -- a lane: against the nearer of its two rows
                            p_rd <= w_rn(3 downto 0); p_rn <= w_rn(4);
                        end if;
                        p_wr <= w_rb(3 downto 0);
                    else
                        -- code 0 no test, 1 behind layer 1, 2 the sky; the engine says which layers there are
                        p_rd <= to_unsigned(1, 4); p_rn <= '1';
                        if ru_d(26) = '1' then p_rn <= not k_l1; end if;
                        if ru_d(27) = '1' then
                            p_rd <= "00" & k_l2;
                            if k_l2 /= 0 then p_rn <= '0'; end if;
                        end if;
                        p_wr <= "00" & unsigned(ru_d(29 downto 28));
                    end if;
                when 18 =>
                    v_zs := shift_left(resize(w_dz, 13), 4);
                    case w_o is
                        when "000"  => p_zs <= v_zs;
                        when "001"  => p_zs <= shift_right(v_zs, 1);
                        when "010"  => p_zs <= shift_right(v_zs, 2);
                        when "011"  => p_zs <= shift_right(v_zs, 3);
                        when "100"  => p_zs <= shift_right(v_zs, 4);
                        when "101"  => p_zs <= shift_right(v_zs, 5);
                        when others => p_zs <= shift_right(v_zs, 6);
                    end case;
                    p_rdy <= '1';
                when 19 =>                                      -- until the beam has it
                    w_c <= w_c;
                    if p_take = '1' then
                        p_rdy <= '0';
                        w_n   <= w_n - 1;
                        if w_n = 0 then
                            p_brk <= '1'; w_c <= to_unsigned(20, 5);
                        else
                            p_brk <= '0'; w_c <= to_unsigned(7, 5);
                        end if;
                    end if;
                when 22 =>                                      -- enough for this field
                    if w_ps = 0 then w_c <= (others => '0'); else w_c <= w_c; end if;
                when others =>                                  -- the next run
                    p_brk <= '1';
                    w_c   <= (others => '0');
                    if w_i = C_NRUN - 1 then
                        w_i   <= (others => '0');
                        w_mir <= k_mir and not w_mir;
                        if (k_mir and not w_mir) = '0' then
                            w_ps <= w_ps + 1;
                            if w_ps = C_MAXPASS - 1 then w_c <= to_unsigned(22, 5); end if;
                        end if;
                    else
                        w_i <= w_i + 1;
                    end if;
            end case;
            if s_zgo = '1' then w_ps <= (others => '0'); end if;
        end if;
    end process p_walk;

    ---------------------------------------------------------------------------
    -- [F] beam: x and y simply go on from edge to edge (n steps are exactly the edge), the level starts anew.
    -- One adder an axis: a vertex is loaded by adding it to zero, and the start of a stroke lies 16 steps back.
    -- A line has light from c_set to t_end; a stroke may begin until t_last.  A stroke that is ready when the time is over
    -- waits for the next line.
    ---------------------------------------------------------------------------
    p_line : process(clk)
        variable v_d : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            if s_long = '1' then v_d := "0000" & b_ps & '0'; else v_d := "00000" & b_ps; end if;
            t_end <= c_end - v_d;
            if s_long = '1' then t_last <= t_end - 16; else t_last <= t_end - 12; end if;
            t_l <= t_l + 1;
            if t_l(10 downto 4) = t_last then t_rm <= '0'; end if;
            if t_l(10 downto 4) = t_end then t_ov <= '1'; end if;
            if t_l(7 downto 0) = c_set then t_set <= '1'; end if;
            if s_go = '1' then
                t_l <= (others => '0');
                t_set <= '0'; t_rm <= '1'; t_ov <= '0';
                b_ps <= b_ps + 1;
            end if;
            if s_zgo = '1' then b_ps <= b_ps + 1; end if;
        end if;
    end process p_line;

    p_beam : process(clk)
        variable v_mv, v_c : std_logic;
        variable v_tk : boolean;
        variable v_ox  : signed(23 downto 0);
        variable v_oy  : signed(22 downto 0);
        variable v_nx  : signed(24 downto 0);
        variable v_ny  : signed(23 downto 0);
    begin
        if rising_edge(clk) then
            p_take <= '0';
            b_div  <= b_div + 1;
            case to_integer(s_fmt) is
                when 0      => b_ce <= '1';
                when 1      => b_ce <= b_div(0);
                when others => b_ce <= b_div(0) and b_div(1);
            end case;

            v_mv := '0';
            v_tk := false;
            b_ld <= '0';
            case b_st is
                when B_FIND =>
                    b_on <= '0';
                    b_sc <= to_unsigned(15, 5);
                    if t_ov = '1' or t_rm = '1' then
                        if b_res = '1' then                     -- the rest of an edge: 16 steps before the cut
                            b_sc <= to_unsigned(31, 5);
                            b_bk <= '1';
                            b_st <= B_BACK;
                        elsif p_rdy = '1' and p_take = '0' then
                            v_tk := true;
                            b_ld <= '1';
                            b_st <= B_LOAD;
                        end if;
                    end if;
                when B_LOAD =>
                    v_mv := '1';
                    b_bk <= '1';
                    b_st <= B_BACK;
                when B_BACK =>
                    v_mv := '1';
                    b_sc <= b_sc - 1;
                    if b_sc = 0 then b_st <= B_SLEW; b_bk <= '0'; b_sc <= (others => '0'); end if;
                when B_SLEW =>                                  -- 32 clocks after the follower has come to rest
                    b_sc <= b_sc + 1;
                    if d_nx = '0' or d_ny = '0' then
                        b_sc <= (others => '0');
                    elsif b_sc = 31 then
                        b_sc <= b_sc;
                        if t_ov = '0' and t_set = '1' then b_st <= B_RUN; b_sc <= (others => '0'); end if;
                    end if;
                when B_RUN =>
                    if b_ce = '1' then
                        v_mv := '1';
                        b_sc <= b_sc + 1;
                        if b_sc(3 downto 0) = 15 then b_st <= B_DRAW; b_on <= '1'; end if;
                    end if;
                when B_DRAW =>
                    -- a late edge: the beam waits for it on the vertex
                    if b_ce = '1' and (b_n0 = '0' or p_brk = '1' or (p_rdy = '1' and p_take = '0')) then
                        v_mv := '1';
                        b_z  <= unsigned(signed(b_z) + resize(b_zs, 16));
                        b_n  <= b_n - 1;
                        if b_n = 1 then b_n0 <= '1'; end if;
                        if b_n0 = '1' and t_ov = '0' and p_brk = '0' then
                            v_tk := true;
                        elsif b_n0 = '1' or t_ov = '1' then
                            b_st  <= B_OUT; b_on <= '0';
                            b_res <= not b_n0;
                        end if;
                    end if;
                    b_sc <= (others => '0');
                when B_OUT =>                                   -- straight on while the light fades
                    if b_ce = '1' then
                        v_mv := '1';
                        b_sc <= b_sc + 1;
                        if b_sc(3 downto 0) = 15 then b_st <= B_FIND; end if;
                    end if;
            end case;
            if b_st = B_BACK then b_res <= '0'; end if;

            if v_tk then
                p_take <= '1';
                b_sx <= p_sx; b_sy <= p_sy; b_zs <= p_zs; b_z <= p_za & "00000000";
                b_n  <= p_n;  b_n0 <= '0';
                b_rd <= p_rd; b_rn <= p_rn; b_wr <= p_wr; b_we <= p_we; b_lt <= p_lt; b_mir <= p_mir;
            end if;

            v_c := '0'; v_ox := resize(b_sx, 24); v_oy := resize(b_sy, 23);
            if b_bk = '1' then v_c := '1'; v_ox := not v_ox; v_oy := not v_oy; end if;
            if b_ld = '1' then
                v_ox := "00" & signed(p_xs) & "00000000";
                v_oy := "00" & signed(p_ys) & "00000000";
            end if;
            v_nx := (b_x & '1') + (v_ox & v_c);
            v_ny := (b_y & '1') + (v_oy & v_c);
            if b_st = B_FIND then
                if v_tk then b_x <= (others => '0'); b_y <= (others => '0'); end if;
            elsif v_mv = '1' then
                b_x <= v_nx(24 downto 1); b_y <= v_ny(23 downto 1);
            end if;
        end if;
    end process p_beam;

    ---------------------------------------------------------------------------
    -- [G] sight: the beam's place, 1 on the screen, 2 .. 4 against the height layer
    ---------------------------------------------------------------------------
    hl_ra <= b_rd(C_LAYB - 1 downto 0) & v_x(12 downto 6);
    p_hl : process(clk)
    begin
        if rising_edge(clk) then
            if hl_we = '1' then hl_ram(to_integer(hl_wa)) <= hl_wd; end if;
            hl_q <= hl_ram(to_integer(hl_ra));
        end if;
    end process p_hl;

    p_sight : process(clk)
        variable v_a, v_b : signed(14 downto 0);
        variable v_s  : signed(15 downto 0);
        variable v_le : std_logic;
        variable v_wt : signed(7 downto 0);
        variable v_wd : signed(7 downto 0);
    begin
        if rising_edge(clk) then
            -- 1
            if b_x(23) = '1' or b_x(22 downto 20) = "000" then v_x <= (others => '0');
            elsif b_x(22) = '1' or b_x(21 downto 20) = "11" then v_x <= (others => '1');
            else v_x <= b_x(21) & unsigned(b_x(19 downto 8)); end if;
            v_y <= f_edge(b_y(22 downto 8));
            v_a := (others => '0'); v_b := b_y(22 downto 8);
            if b_mir = '1' then v_a := signed('0' & k_axis); v_b := not v_b; end if;
            v_s  := (v_a & '1') + (v_b & b_mir);
            v_ym <= v_s(15 downto 1);
            v_on <= b_on;
            -- 2
            o_x  <= v_x;
            o_y  <= f_edge(v_ym);
            if C_SHEEN then                                     -- on water it swings to the sides, the nearer the wider
                v_wt := signed('0' & f_tri7(unsigned(v_ym(8 downto 1)) + k_shn(10 downto 3))) - to_signed(64, 8);
                case to_integer(unsigned(v_ym(12 downto 9)) - k_axis(13 downto 10)) is
                    when 0      => v_wob <= shift_right(v_wt, 3);
                    when 1      => v_wob <= shift_right(v_wt, 2);
                    when 2 | 3  => v_wob <= shift_right(v_wt, 1);
                    when others => v_wob <= v_wt;
                end case;
                v_wd := v_wob;
                if b_mir = '0' or k_wob = '0' or v_x(12 downto 7) = "000000" or v_x(12 downto 7) = "111111" then v_wd := (others => '0'); end if;
                o_x <= unsigned(signed(v_x) + resize(v_wd, 13));
            end if;
            v_q2 <= v_y(12 downto 5);
            v_c2 <= v_x(12 downto 5);
            if v_x(12 downto 7) /= "000000" and v_x(12 downto 7) /= "111111" then v_xw2 <= '1'; else v_xw2 <= '0'; end if;
            v_o2 <= v_on;
            -- 3
            hl_d <= hl_q;
            v_q3 <= v_q2; v_c3 <= v_c2; v_xw3 <= v_xw2; v_o3 <= v_o2;
            if o_y(12 downto 8) >= 3 and o_y(12 downto 8) <= 28 then v_yw3 <= '1'; else v_yw3 <= '0'; end if;
            -- 4: seen; and the layer it writes, in the second half of a column
            if b_rn = '1' or v_q3 <= unsigned(hl_d) then v_le := '1'; else v_le := '0'; end if;
            v_vis <= v_o3 and v_xw3 and v_yw3 and v_le;
            hl_we <= v_o3 and v_xw3 and b_we and v_c3(0);
            hl_wa <= b_wr(C_LAYB - 1 downto 0) & v_c3(7 downto 1);
            if v_le = '1' then hl_wd <= std_logic_vector(v_q3); else hl_wd <= hl_d; end if;
        end if;
    end process p_sight;

    -- the follower: near by it copies, else it goes 64 units a clock
    p_fol : process(clk)
        variable v_t : signed(7 downto 0);
    begin
        if rising_edge(clk) then
            v_t := signed('0' & o_x(12 downto 6)) - signed('0' & d_x(12 downto 6));
            d_nx <= '0';
            if v_t = "00000000" or v_t = "00000001" or v_t = "11111111" then d_x <= o_x; d_nx <= '1';
            elsif v_t(7) = '1' then d_x(12 downto 6) <= d_x(12 downto 6) - 1;
            else                    d_x(12 downto 6) <= d_x(12 downto 6) + 1; end if;
            v_t := signed('0' & o_y(12 downto 6)) - signed('0' & d_y(12 downto 6));
            d_ny <= '0';
            if v_t = "00000000" or v_t = "00000001" or v_t = "11111111" then d_y <= o_y; d_ny <= '1';
            elsif v_t(7) = '1' then d_y(12 downto 6) <= d_y(12 downto 6) - 1;
            else                    d_y(12 downto 6) <= d_y(12 downto 6) + 1; end if;
        end if;
    end process p_fol;

    ---------------------------------------------------------------------------
    -- the level: the edge's x the camera's light (255 - K6 (15 - T) / 4) less the sheen's shadow, a value every 8 clocks
    ---------------------------------------------------------------------------
    p_level : process(clk)
        variable v_b, v_dk : unsigned(8 downto 0);
        variable v_s0, v_s1 : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            if v_y(12 downto 8) < c_r0 then cb_a <= c_r0 & v_x(12 downto 7);
            else cb_a <= v_y(12 downto 8) & v_x(12 downto 7); end if;
            if b_lt = '1' then z_t <= not unsigned(cb_d); else z_t <= (others => '0'); end if;
            v_s0 := (others => '0'); v_s1 := (others => '0');
            if z_t(0) = '1' then v_s0 := v_s0 + resize(k_ck, 8); end if;
            if z_t(1) = '1' then v_s0 := v_s0 + shift_left(resize(k_ck, 8), 1); end if;
            if z_t(2) = '1' then v_s1 := v_s1 + resize(k_ck, 8); end if;
            if z_t(3) = '1' then v_s1 := v_s1 + shift_left(resize(k_ck, 8), 1); end if;
            z_ct <= resize(v_s0, 10) + shift_left(resize(v_s1, 10), 2);
            z_w  <= not z_ct(9 downto 2);
            z_lv <= b_z(15 downto 8);
            if C_SHEEN then                                     -- bands that run across the picture; a quarter of the light always stays
                z_ph <= v_x(10 downto 0) + v_y(10 downto 0) + k_shn;
                case to_integer(z_ph(10 downto 8)) is
                    when 0      => z_sd <= (others => '0');
                    when 1 | 7  => z_sd <= '0' & k_shd(7 downto 1);
                    when others => z_sd <= k_shd;
                end case;
                v_dk := resize(z_ct(9 downto 2), 9) + resize(z_sd, 9);
                if v_dk >= 192 then z_w <= "00111111"; else z_w <= not v_dk(7 downto 0); end if;
            end if;
            z_n <= z_n + 1;
            v_b := resize(zb_h, 9); if zb_l(0) = '1' then v_b := resize(zb_h, 9) + resize(zb_m, 9); end if;
            if z_n = 7 then
                zb_h <= (others => '0'); zb_l <= z_lv; zb_m <= z_w;
                z_v  <= v_b(8 downto 1);
            else
                zb_h <= v_b(8 downto 1); zb_l <= '0' & zb_l(7 downto 1);
            end if;
            z_g <= v_vis & z_g(5 to C_ZLAG);
            z_o <= (others => '0');
            if z_g(C_ZLAG + 1) = '1' then z_o <= z_v; end if;
        end if;
    end process p_level;

    beam : entity work.xyb_beam
        generic map (G_ZLAG => C_ZLAG - 1)
        port map (clk => clk, sd => s_sd, cb_r => s_cbr, long => s_long, act => s_act, inj => s_inj,
                  x => d_x, y => d_y, z => z_o, o_r => q_r, o_g => q_g, o_b => q_b);
    data_out.r <= std_logic_vector(q_r) when q_av = '1' else (others => '0');
    data_out.g <= std_logic_vector(q_g) when q_av = '1' else (others => '0');
    data_out.b <= std_logic_vector(q_b) when q_av = '1' else (others => '0');
    data_out.avid <= q_av;
end architecture rtl;
