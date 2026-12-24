-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Hopf XYZ v0.1.0 -- the Hopf fibration for an X-Y monitor: 1 V R = X, G = Y, B = Z (beam level).  The linked
-- rings of Tenbit's Hopf, here traced one after the other by the beam itself instead of scanned as a picture.
--
--   K1  Mode     Torus / Nested / Fibonacci / Meridian / Spiral / Figure-8 / Links / Villarceau
--   K2  Fibers   24 .. 85 rings               K3  Spread    how far the base points spread
--   K4  Tube     single lines .. fat tubes    K5  View      side-on .. down the axis, closing in
--   K6  Camera   the picture as beam level along the lines (0 = plain lines)
--   S7  Jacks    X Y Z / Z Y X (the other order of the colour pair)     S8  Band  Rings / Ribbons
--   S9  Comet    a bright head and a fading tail on every ring          S10 Flow  dashes streaming round
--   S11 Source   Video / Osc                  P12 TURN      the 4-D rotation, 0 .. 90 degrees
--
-- Engine:
--   per field: Hopf's accumulator machine (hopf.vhd has the story, hopf_xyz.py the program and an exact emulator)
--     turns the fibres in four dimensions and writes six words a ring: the ellipse the ring projects to, as the
--     beam traces it,  x = cx + A cos t + B sin t,  y = cy + H sin t,  for the tube's outer and inner edge (or the
--     ribbon's two), a beam level and a size class.
--   per line: one stroke.  A stroke is a whole turn of a small ring, half a turn of a larger, a quarter of the
--     largest, so the beam moves at much the same speed everywhere.  Its ellipse is taken between the two edges
--     (five strands a tube, one a pass), and two oscillators, one an axis, run it without a multiplier:
--     u += v / 2^k, v -= u / 2^k.  Strokes start on a quarter turn, where cos and sin are 0 and +-1.  The beam
--     goes to the start with Z off, waits there, runs in, draws, and runs out over the arc the next stroke
--     fades in on, so the joints don't show.
--   beam level: the ring's level x the comet's tail x the camera at the beam's place (two serial multipliers, a
--     value every 8 clocks), gated by the stroke, the screen's edge and the dashes, then xyb_beam's soft fades.
--   camera: the middle square of the picture as 128 x 64 cells of 4 bits, stretched to the field's own range.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.core_config_pkg.all;
use work.hopf_xyz_pkg.all;
use work.all;

architecture hopf_xyz of program_top is
    constant C_LAT  : integer := 24;                                    -- = processing_delay_clks
    constant C_ZLAG : integer := 20;                                    -- the beam level's way behind x and y

    function f_tri7(v : unsigned(7 downto 0)) return unsigned is
    begin
        if v(7) = '1' then return not v(6 downto 0); else return v(6 downto 0); end if;
    end function;

    attribute no_rw_check : boolean;

    ---------------------------------------------------------------------------
    -- [A] timing, switches, field constants
    signal s_sd, s_cbr, s_act, s_go, s_zone, s_zgo : std_logic;
    signal s_fmt  : unsigned(1 downto 0);
    signal s_inj  : std_logic_vector(2 downto 0);
    signal s_tick : unsigned(9 downto 0);
    signal q_av   : std_logic;
    signal s_long, s_half : std_logic := '0';                           -- HD fades; 1080 lines: the beam at half pace
    signal s_xs   : unsigned(2 downto 0) := to_unsigned(2, 3);          -- 4 = fewer rings (SD)
    signal s_tm   : unsigned(15 downto 0) := (others => '0');           -- 2^-14 s ticks (the engine's clock)
    signal s_fpa  : unsigned(19 downto 0) := (others => '0');           -- the dashes' way round (turns, Q20)
    signal s_ota  : unsigned(15 downto 0) := (others => '0');           -- the Osc's drift
    signal s_flow, s_osc, s_comet : std_logic := '0';
    signal e_rib  : std_logic := '0';                                   -- latched at the engine's start
    signal c_nr   : unsigned(6 downto 0) := (others => '0');
    signal c_camh, c_caml : unsigned(9 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- [C] the per-field engine
    constant OP_LD   : std_logic_vector(3 downto 0) := x"0";
    constant OP_ADD  : std_logic_vector(3 downto 0) := x"1";
    constant OP_SUB  : std_logic_vector(3 downto 0) := x"2";
    constant OP_MUL  : std_logic_vector(3 downto 0) := x"3";
    constant OP_LDI  : std_logic_vector(3 downto 0) := x"4";
    constant OP_ADDI : std_logic_vector(3 downto 0) := x"5";
    constant OP_AL2  : std_logic_vector(3 downto 0) := x"6";
    constant OP_MULI : std_logic_vector(3 downto 0) := x"7";
    constant OP_ST   : std_logic_vector(3 downto 0) := x"8";
    constant OP_IN   : std_logic_vector(3 downto 0) := x"9";
    constant OP_OUT  : std_logic_vector(3 downto 0) := x"A";
    constant OP_SHR  : std_logic_vector(3 downto 0) := x"B";
    constant OP_SKIP : std_logic_vector(3 downto 0) := x"C";
    constant OP_JMP  : std_logic_vector(3 downto 0) := x"D";
    constant OP_CALL : std_logic_vector(3 downto 0) := x"E";
    constant OP_SPC  : std_logic_vector(3 downto 0) := x"F";
    constant MD_ALU : unsigned(2 downto 0) := "000";
    constant MD_MUL : unsigned(2 downto 0) := "001";
    constant MD_SHR : unsigned(2 downto 0) := "010";
    constant MD_SHL : unsigned(2 downto 0) := "011";
    constant MD_CMP : unsigned(2 downto 0) := "100";
    constant MD_DIV : unsigned(2 downto 0) := "101";
    constant MD_SQT : unsigned(2 downto 0) := "110";
    signal rf_ram : t_c_ho_rfi := C_HO_RFI;
    attribute no_rw_check of rf_ram : signal is true;
    signal rf_q   : std_logic_vector(31 downto 0) := (others => '0');
    signal rf_ra  : unsigned(7 downto 0);
    signal e_run  : std_logic := '0';
    signal e_ph   : unsigned(1 downto 0) := "11";
    signal e_pc   : unsigned(10 downto 0) := (others => '0');
    type t_stk is array (0 to 1) of unsigned(10 downto 0);             -- the program nests two deep
    signal e_stk  : t_stk := (others => (others => '0'));
    signal e_x    : unsigned(7 downto 0) := (others => '0');
    signal e_adr  : unsigned(8 downto 0) := (others => '0');
    signal uca_q, ucb_q, ucc_q : std_logic_vector(15 downto 0) := x"F001";
    signal e_sel  : std_logic_vector(1 downto 0) := "00";
    signal e_ir   : std_logic_vector(15 downto 0);
    signal e_irf  : std_logic_vector(15 downto 0) := x"F001";
    signal e_acc, e_b : signed(48 downto 0) := (others => '0');
    signal e_md   : unsigned(2 downto 0) := MD_ALU;
    signal e_cnt  : unsigned(5 downto 0) := (others => '0');
    signal e_shc  : unsigned(4 downto 0) := (others => '0');
    signal e_sub  : unsigned(1 downto 0) := "00";
    signal x_gate, x_inv, x_cin, x_mx, x_cls, x_st, x_out, x_halt, x_fin : std_logic := '0';
    signal x_sg, x_w : std_logic := '0';                                -- a compare's sign, registered; its wait
    signal e_bx   : signed(48 downto 0) := (others => '0');             -- the adder operand, registered (gated, inverted)
    signal e_ci, x_pw : std_logic := '0';                               -- its carry in; the operand's wait clock
    signal x_simm, x_srom, x_sin, x_bmul, x_bld : std_logic := '0';     -- the operand's selects, decoded a clock ahead
    signal x_shl, x_shr, x_si : std_logic := '0';                       -- the accumulator: << 1 (fill x_si); sum >> 1
    signal e_asel : std_logic_vector(48 downto 0);                      -- its per-bit select, kept: the sum passes
    attribute keep : boolean;                                           -- a single LUT on its way in
    attribute keep of e_asel : signal is true;
    signal ds_r   : unsigned(32 downto 0) := (others => '0');
    signal ds_q   : unsigned(30 downto 0) := (others => '0');
    signal ds_s, ds_sat : std_logic := '0';
    signal ds_nb, ds_tr : std_logic := '0';                             -- the remainder unit's next bit in, trial flag
    signal w_in, w_inr : signed(16 downto 0) := (others => '0');
    signal w_op   : signed(31 downto 0);                                -- the operand: rf, immediate, IN, ROM, DIV / SQRT
    signal e_wdog : unsigned(3 downto 0) := (others => '0');
    signal k_nr   : unsigned(6 downto 0) := (others => '0');
    signal k_clo  : unsigned(9 downto 0) := (others => '0');
    signal k_crg  : unsigned(4 downto 0) := (others => '0');
    signal k_ck   : unsigned(5 downto 0) := (others => '0');

    -- [C][B] ring table: 85 records of 6 words.  One bank: the beam may meet a ring that is being rewritten, half
    -- old and half new, which is a ring in between
    type t_dt is array (0 to 511) of std_logic_vector(31 downto 0);
    signal dt_ram : t_dt := (others => (others => '0'));
    attribute no_rw_check of dt_ram : signal is true;
    signal dt_we  : std_logic := '0';
    signal dt_wa  : unsigned(8 downto 0) := (others => '0');
    signal dt_wd  : std_logic_vector(31 downto 0);                      -- = e_acc (31:0): unchanged through the write
    signal dt_ra  : unsigned(8 downto 0) := (others => '0');
    signal dt_q, dt_f : std_logic_vector(31 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- [B] the beam
    type t_bst is (B_LOAD, B_WAIT, B_SETTLE, B_DRAW);
    signal b_st   : t_bst := B_LOAD;
    signal b_n    : unsigned(6 downto 0) := (others => '0');            -- load: word slot (6:4), step (3:0)
    signal b_ring : unsigned(6 downto 0) := (others => '0');
    signal b_base : unsigned(8 downto 0) := (others => '0');            -- 6 x ring
    signal b_j    : unsigned(1 downto 0) := (others => '0');            -- the stroke of the ring
    signal b_q    : unsigned(2 downto 0) := (others => '0');            -- the strand, quarters from edge 1 to edge 2
    signal b_lvl  : unsigned(7 downto 0) := (others => '0');
    signal b_cls  : unsigned(1 downto 0) := (others => '0');
    signal b_sns  : std_logic := '0';
    signal b_r    : unsigned(1 downto 0) := (others => '0');            -- the quarter the stroke starts on
    signal l_acc, l_d : signed(16 downto 0) := (others => '0');
    signal b_cx, b_cy : signed(16 downto 0) := (others => '0');
    signal o_xp, o_xq, o_yp, o_yq : signed(22 downto 0) := (others => '0');   -- the oscillators, 6 fraction bits
    signal o_ph, o_ce : std_logic := '0';
    signal b_sc   : unsigned(7 downto 0) := (others => '0');
    signal b_c    : unsigned(9 downto 0) := (others => '0');
    signal c_set  : unsigned(7 downto 0) := (others => '0');            -- clocks to settle
    signal c_run  : unsigned(5 downto 0) := (others => '0');            -- steps of the run in and the run out
    signal c_off, c_end : unsigned(9 downto 0) := (others => '0');      -- Z off; the end of the run out
    signal b_z    : std_logic := '0';                                   -- the stroke's light
    signal b_ph   : unsigned(19 downto 0) := (others => '0');           -- turns, Q20
    signal b_inc  : unsigned(11 downto 0) := (others => '0');
    signal b_head : unsigned(6 downto 0) := (others => '0');
    signal p_x, p_y : signed(17 downto 0) := (others => '0');
    signal p_z1, p_z2, p_on : std_logic := '0';
    signal p_bx, p_by : unsigned(12 downto 0) := (others => '0');
    signal p_th   : unsigned(19 downto 0) := (others => '0');
    signal p_dash : std_logic := '0';
    signal p_dp   : unsigned(3 downto 0) := (others => '0');
    -- the level
    signal z_n    : unsigned(2 downto 0) := (others => '0');
    signal z_tail : unsigned(7 downto 0) := (others => '1');
    signal z_t    : unsigned(3 downto 0) := (others => '1');
    signal z_w    : unsigned(7 downto 0) := (others => '1');
    signal za_h, zb_h : unsigned(7 downto 0) := (others => '0');
    signal za_l, zb_l : unsigned(7 downto 0) := (others => '0');
    signal za_m, zb_m : unsigned(7 downto 0) := (others => '0');
    signal z_v    : unsigned(7 downto 0) := (others => '0');
    signal z_g    : std_logic_vector(3 to C_ZLAG - 1) := (others => '0');
    signal z_o    : unsigned(7 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- [S] camera
    type t_cam is array (0 to 8191) of std_logic_vector(3 downto 0);
    signal cam    : t_cam := (others => (others => '0'));
    attribute no_rw_check of cam : signal is true;
    signal cam_q  : std_logic_vector(3 downto 0) := (others => '0');
    signal cam_ra : unsigned(12 downto 0) := (others => '0');
    signal cam_wa : unsigned(12 downto 0) := (others => '0');
    signal cam_wd : std_logic_vector(3 downto 0) := (others => '0');
    signal cam_we : std_logic := '0';
    signal s_avq  : std_logic := '0';
    signal c_x0, c_xc : unsigned(8 downto 0) := (others => '0');        -- pixels left of the square
    signal c_wd   : unsigned(10 downto 0) := (others => '1');           -- its width
    signal c_xa   : unsigned(10 downto 0) := (others => '0');
    signal c_col  : unsigned(6 downto 0) := (others => '0');
    signal c_in   : std_logic := '0';
    signal c_ln, c_lh, c_ya : unsigned(10 downto 0) := (others => '1');
    signal c_row  : unsigned(5 downto 0) := (others => '0');
    signal s_ox, s_oy : unsigned(7 downto 0) := (others => '0');
    signal s_in   : unsigned(7 downto 0) := (others => '0');
    signal s_f    : unsigned(11 downto 0) := (others => '0');
    signal c_e    : std_logic_vector(0 to 5) := (others => '0');        -- a cell's end, along the pipe
    signal c_c    : unsigned(7 downto 0) := (others => '0');
    signal s_cmin : unsigned(7 downto 0) := (others => '1');
    signal s_cmax : unsigned(7 downto 0) := (others => '0');
    signal c_v    : unsigned(7 downto 0) := (others => '0');
    signal c_p0, c_p1, c_p2 : unsigned(9 downto 0) := (others => '0');
    signal c_s0   : unsigned(12 downto 0) := (others => '0');
    signal c_a    : unsigned(12 downto 0) := (others => '0');
    signal q_r, q_g, q_b : unsigned(9 downto 0);

begin
    ---------------------------------------------------------------------------
    -- block RAMs
    ---------------------------------------------------------------------------
    p_dtram : process(clk)
    begin
        if rising_edge(clk) then
            dt_q <= dt_ram(to_integer(dt_ra));
            if dt_we = '1' then dt_ram(to_integer(dt_wa)) <= dt_wd; end if;
        end if;
    end process p_dtram;
    dt_wd <= std_logic_vector(e_acc(31 downto 0));

    p_cam : process(clk)
    begin
        if rising_edge(clk) then
            cam_q <= cam(to_integer(cam_ra));
            if cam_we = '1' then cam(to_integer(cam_wa)) <= cam_wd; end if;
        end if;
    end process p_cam;

    ---------------------------------------------------------------------------
    -- [A] TIMING, SWITCHES, FIELD CONSTANTS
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
            if s_fmt = "00" then s_xs <= to_unsigned(4, 3); else s_xs <= to_unsigned(2, 3); end if;
            s_long <= s_fmt(0) or s_fmt(1);
            s_half <= s_fmt(1);
            -- a turn (class 0) is 402 steps of 2 clocks at HD, 201 at SD; run in and out = half a fade + 4 clocks
            case to_integer(s_fmt) is
                when 0      => c_set <= to_unsigned(128, 8); c_run <= to_unsigned(20, 6);
                               c_off <= to_unsigned(422, 10); c_end <= to_unsigned(442, 10);
                when 1      => c_set <= to_unsigned(200, 8); c_run <= to_unsigned(36, 6);
                               c_off <= to_unsigned(840, 10); c_end <= to_unsigned(876, 10);
                when others => c_set <= to_unsigned(160, 8); c_run <= to_unsigned(18, 6);
                               c_off <= to_unsigned(822, 10); c_end <= to_unsigned(840, 10);
            end case;
            if s_zgo = '1' then
                s_tm  <= s_tm + resize(s_tick, 16);
                s_fpa <= s_fpa + shift_left(resize(s_tick, 20), 2);     -- a dash (1/16 turn) a second
                s_ota <= s_ota + resize(s_tick, 16);
                s_comet <= registers_in(6)(2);
                s_flow  <= registers_in(6)(3);
                s_osc   <= registers_in(6)(4);
                -- the camera's range over the last field (IN CAM: x 4)
                c_camh <= s_cmax & "00"; c_caml <= s_cmin & "00";
                if e_run = '0' then
                    c_nr <= k_nr;
                end if;
            end if;
        end if;
    end process p_ctrl;

    ---------------------------------------------------------------------------
    -- [C] THE PER-FIELD ENGINE.  Three clocks per micro-op (ROM word -> RF read,
    -- operand, execute); MUL is a serial 24 x 24 shift-add with a post-shift
    -- (right shifts run through the adder too), DIV a 47-step restoring quotient
    -- and SQRT an 18-pair restoring root on the shared remainder unit (its next
    -- bit, subtrahend and trial flag registered a clock ahead), MIN / MAX / CLS a
    -- compare (its sign registered, acted on a clock later) then a load through
    -- the adder.  hopf_xyz.py emulates it exactly.  Started at a
    -- zone start when it has halted; a watchdog restarts it after 15 zones.
    ---------------------------------------------------------------------------
    e_ir  <= ucb_q when e_sel = "01" else ucc_q when e_sel = "10" else uca_q;
    rf_ra <= unsigned(e_ir(7 downto 0)) + e_x when e_ir(8) = '1' else unsigned(e_ir(7 downto 0));

    -- (every IN source is unsigned and at most 16 bits; K2 is scaled for SD by the microcode; read for the
    -- next micro-op in its decode clock, into w_inr)
    with e_ir(3 downto 0) select w_in <=
        signed(resize(unsigned(registers_in(to_integer(unsigned(e_ir(2 downto 0))))), 17))
                                                 when x"0" | x"1" | x"2" | x"3" | x"4" | x"5" | x"6" | x"7",
        signed(resize(s_xs, 17))                 when x"9",
        signed(resize(c_caml, 17))               when x"A",
        signed(resize(s_tm, 17))                 when x"D",
        signed(resize(c_camh, 17))               when x"E",
        (others => '0')                          when others;
    -- every operand e_b takes, as one 32-bit value (the multiply's sits 24 up in e_b)
    w_op <= to_signed(2147483647, 32) when e_ph(1) = '1' and ds_sat = '1' and e_md = MD_DIV else
            signed(resize(ds_q, 32)) when e_ph(1) = '1' else
            resize(signed(e_irf(11 downto 0)), 32) when x_simm = '1' else
            resize(signed(ucc_q), 32) when x_srom = '1' else
            resize(w_inr, 32) when x_sin = '1' else
            signed(rf_q);

    e_asel(0) <= x_si when x_shl = '1' else x_shr;
    g_asel : for i in 1 to 48 generate
        e_asel(i) <= e_acc(i - 1) when x_shl = '1' else x_shr;
    end generate;

    p_eng : process(clk)
        variable v_op  : std_logic_vector(3 downto 0);
        variable v_arg : std_logic_vector(11 downto 0);
        variable v_fetch, v_rom, v_done, v_cond, v_qb : std_logic;
        variable v_aclr, v_aclu, v_upd, v_neg : std_logic;
        variable v_nx  : std_logic_vector(48 downto 0);
        variable v_g, v_i, v_c, v_gn, v_in, v_cn : std_logic;
        variable v_t   : signed(49 downto 0);
        variable v_sum : signed(48 downto 0);
        variable v_r2  : unsigned(32 downto 0);
        variable v_tr  : signed(33 downto 0);
        variable v_a   : unsigned(8 downto 0);
        variable v_wa  : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            v_op := e_irf(15 downto 12);
            v_arg := e_irf(11 downto 0);
            v_fetch := '0'; v_rom := '0'; v_done := '1';
            v_aclr := '0'; v_aclu := '0'; v_upd := '0'; v_neg := '0';
            v_g := x_gate; v_i := x_inv; v_c := x_cin;
            if e_ph = "00" then
                rf_q <= rf_ram(to_integer(rf_ra));
            end if;
            if e_irf(8) = '1' then v_wa := unsigned(v_arg(7 downto 0)) + e_x;
            else v_wa := unsigned(v_arg(7 downto 0)); end if;
            if e_run = '1' and e_ph = "10" and x_st = '1' then
                rf_ram(to_integer(v_wa)) <= std_logic_vector(e_acc(31 downto 0));
            end if;

            -- the adder; its operand e_bx is registered: e_b gated and inverted for a subtract, zero after an op's
            -- operand clock, so an op that loads e_b and adds it waits a clock (x_pw) for it
            v_t := (e_acc & '1') + (e_bx & e_ci);
            v_sum := v_t(49 downto 1);
            -- the remainder unit (DIV: one dividend bit a step; SQRT: one radicand bit a step, a trial every two);
            -- its next bit (ds_nb) and trial flag (ds_tr) are registered a clock ahead; the subtrahend is e_b (32:0)
            -- (DIV: the divisor; SQRT: 4 root + 1, loaded on the clock before each trial)
            v_r2 := ds_r(31 downto 0) & ds_nb;
            v_tr := signed('0' & v_r2) - signed('0' & unsigned(e_b(32 downto 0)));
            v_qb := not v_tr(33);

            dt_we <= '0';
            if dt_we = '1' then dt_wa <= dt_wa + 1; end if;

            if s_zgo = '1' and (e_run = '0' or e_wdog = 15) then
                e_run <= '1'; e_pc <= (others => '0'); e_ph <= "11"; e_wdog <= (others => '0');
                e_rib <= registers_in(6)(1);
            elsif e_run = '1' then
                if s_zgo = '1' then e_wdog <= e_wdog + 1; end if;
                case e_ph is
                    when "11" =>
                        v_fetch := '1';
                        e_ph <= "00";
                    when "00" =>
                        e_irf <= e_ir;
                        -- the operand path's selects and IN value for the micro-op being taken
                        w_inr <= w_in;
                        case e_ir(15 downto 12) is
                            when OP_LDI | OP_ADDI | OP_MULI => x_simm <= '1';
                            when others => x_simm <= '0';
                        end case;
                        if e_ir(15 downto 12) = OP_IN and e_ir(3 downto 0) = x"B" then x_srom <= '1'; else x_srom <= '0'; end if;
                        if e_ir(15 downto 12) = OP_IN and e_ir(3 downto 0) /= x"B" then x_sin <= '1'; else x_sin <= '0'; end if;
                        case e_ir(15 downto 12) is
                            when OP_MUL | OP_MULI => x_bmul <= '1'; x_bld <= '0';
                            when OP_LD | OP_ADD | OP_SUB | OP_AL2 | OP_LDI | OP_ADDI | OP_IN => x_bmul <= '0'; x_bld <= '1';
                            when others => x_bmul <= '0'; x_bld <= '0';
                        end case;
                        if e_ir(15 downto 12) = OP_IN and e_ir(3 downto 0) = x"B" then v_rom := '1'; end if;
                        e_ph <= "01";
                    when "01" =>
                        -- the operand
                        if x_bmul = '1' then e_b <= resize(w_op(23 downto 0), 25) & to_signed(0, 24);
                        elsif x_bld = '1' then e_b <= resize(w_op, 49); end if;
                        v_g := '0'; v_i := '0'; v_c := '0'; x_st <= '0'; x_out <= '0'; x_halt <= '0';
                        x_fin <= '0'; e_sub <= "00"; e_md <= MD_ALU; x_w <= '0';
                        x_shl <= '0'; x_shr <= '0'; x_si <= '0';
                        case v_op is
                            when OP_LD | OP_LDI | OP_IN =>
                                v_aclr := '1'; v_g := '1';
                                if v_op = OP_IN and v_arg(3 downto 0) = x"B" then e_adr <= e_adr + 1; end if;
                            when OP_ADD | OP_ADDI => v_g := '1';
                            when OP_SUB => v_g := '1'; v_i := '1'; v_c := '1';
                            when OP_MUL | OP_MULI =>
                                v_aclu := '1'; x_shr <= '1';
                                e_md <= MD_MUL; e_cnt <= to_unsigned(23, 6); v_g := e_acc(0);
                                if v_op = OP_MUL then
                                    case v_arg(11 downto 9) is
                                        when "000"  => e_shc <= to_unsigned(0, 5);
                                        when "001"  => e_shc <= to_unsigned(10, 5);
                                        when "010"  => e_shc <= to_unsigned(12, 5);
                                        when "011"  => e_shc <= to_unsigned(14, 5);
                                        when "100"  => e_shc <= to_unsigned(15, 5);
                                        when "101"  => e_shc <= to_unsigned(16, 5);
                                        when "110"  => e_shc <= to_unsigned(20, 5);
                                        when others => e_shc <= to_unsigned(21, 5);
                                    end case;
                                else
                                    e_shc <= (others => '0');
                                end if;
                            when OP_AL2 =>
                                if v_arg(10 downto 9) = "11" then
                                    e_md <= MD_DIV; e_cnt <= to_unsigned(46, 6); x_shl <= '1'; x_si <= e_acc(31);
                                    ds_r <= (others => '0'); ds_q <= (others => '0'); ds_s <= e_acc(31); ds_sat <= '0';
                                    ds_nb <= e_acc(30) xor e_acc(31); ds_tr <= '1';
                                else
                                    e_md <= MD_CMP; v_g := '1'; v_i := '1'; v_c := v_arg(9);
                                    x_mx <= v_arg(9); x_cls <= v_arg(10);
                                end if;
                            when OP_ST  => x_st <= '1';
                            when OP_OUT => x_out <= '1';
                            when OP_SHR =>
                                -- right: through the adder (operand gated off), as the multiply's steps
                                if v_arg(5) = '1' then e_md <= MD_SHL; x_shl <= '1'; else e_md <= MD_SHR; x_shr <= '1'; end if;
                                e_cnt <= resize(unsigned(v_arg(4 downto 0)) - 1, 6);
                            when OP_SPC =>
                                case v_arg(2 downto 0) is
                                    when "001" => x_halt <= '1';
                                    -- NEG, ABS (negative): 0 + ~acc + 1, the operand straight from the accumulator
                                    when "010" => v_aclr := '1'; v_neg := '1';
                                    when "011" => v_aclr := e_acc(48); v_neg := e_acc(48);
                                    when "100" =>
                                        e_md <= MD_SQT; e_cnt <= to_unsigned(35, 6); x_shl <= '1';
                                        ds_r <= (others => '0'); ds_q <= (others => '0');
                                        ds_nb <= e_acc(35); ds_tr <= '0';
                                        if e_acc(48) = '1' then
                                            x_fin <= '1';
                                        elsif e_acc(47 downto 36) /= 0 then
                                            x_fin <= '1'; ds_q <= resize(to_unsigned(262143, 18), 31);
                                        end if;
                                    when others => null;
                                end case;
                            when others => null;
                        end case;
                        -- an op that adds its new operand waits a clock for e_bx
                        x_pw <= v_g;
                        -- the next address
                        case v_arg(2 downto 0) is
                            when "000"  => v_cond := e_acc(48);
                            when "001"  => v_cond := '0';
                            when "010"  => v_cond := e_rib;
                            when others => v_cond := '0';
                        end case;
                        v_cond := v_cond xor v_arg(3);
                        if v_op = OP_SKIP and v_cond = '1' then
                            e_pc <= e_pc + 2;
                        elsif v_op = OP_JMP and (v_arg(11) = '0' or e_acc(48) = '1') then
                            e_pc <= unsigned(v_arg(10 downto 0));
                        elsif v_op = OP_CALL and v_arg(11) = '1' and e_acc(48) = '0' then
                            e_pc <= unsigned(v_arg(10 downto 0));
                        elsif v_op = OP_CALL and v_arg(11) = '0' then
                            e_pc <= unsigned(v_arg(10 downto 0));
                            e_stk(0) <= e_pc + 1; e_stk(1) <= e_stk(0);
                        elsif v_op = OP_SPC and v_arg(2 downto 0) = "000" then
                            e_pc <= e_stk(0); e_stk(0) <= e_stk(1);
                        else
                            e_pc <= e_pc + 1;
                        end if;
                        e_ph <= "10";
                    when others =>
                      if x_pw = '1' then
                        x_pw <= '0'; v_done := '0';                         -- e_bx takes the new operand
                      else
                        case e_md is
                            when MD_ALU =>
                                v_upd := '1';
                            when MD_MUL =>
                                v_upd := '1';
                                v_g := v_sum(1);
                                if e_cnt = 1 then v_i := '1'; v_c := '1'; end if;
                                if e_cnt /= 0 then
                                    e_cnt <= e_cnt - 1; v_done := '0';
                                elsif e_shc /= 0 then
                                    e_md <= MD_SHR; e_cnt <= resize(e_shc - 1, 6); v_done := '0';
                                    v_g := '0';                                     -- the post-shift: no operand
                                end if;
                            when MD_SHR =>
                                v_upd := '1';
                                if e_cnt /= 0 then e_cnt <= e_cnt - 1; v_done := '0'; end if;
                            when MD_SHL =>
                                v_upd := '1';
                                if e_cnt /= 0 then e_cnt <= e_cnt - 1; v_done := '0'; end if;
                            when MD_CMP =>
                                -- a compare's sign is registered (x_sg) and acted on a clock later (x_w)
                                x_sg <= v_sum(48);
                                case e_sub is
                                    when "00" =>
                                        if x_w = '0' then
                                            x_w <= '1'; v_done := '0';
                                        else
                                            x_w <= '0';
                                            if x_sg = x_mx then
                                                v_aclr := '1'; e_sub <= "01"; v_i := '0'; v_c := '0';
                                                v_done := '0';
                                            elsif x_cls = '1' then
                                                e_sub <= "10"; v_i := '0'; v_c := '0'; v_done := '0';
                                            end if;
                                        end if;
                                    when "01" =>
                                        v_upd := '1';
                                        if x_cls = '1' then e_sub <= "10"; v_done := '0'; end if;
                                    when "10" =>
                                        if x_w = '0' then
                                            x_w <= '1'; v_done := '0';
                                        else
                                            x_w <= '0';
                                            if x_sg = '1' then
                                                v_aclr := '1'; e_sub <= "11"; v_i := '1'; v_c := '1';
                                                v_done := '0';
                                            end if;
                                        end if;
                                    when others =>
                                        v_upd := '1';
                                end case;
                            when MD_DIV | MD_SQT =>
                                if x_fin = '0' then
                                    v_upd := '1';
                                    if ds_tr = '1' then
                                        if v_qb = '1' then ds_r <= unsigned(v_tr(32 downto 0)); else ds_r <= v_r2; end if;
                                        ds_q <= ds_q(29 downto 0) & v_qb;
                                        ds_sat <= ds_sat or ds_q(30);
                                    else
                                        ds_r <= v_r2;
                                    end if;
                                    -- the next clock's bit in, trial flag and (SQRT, after its trial) subtrahend
                                    if e_md = MD_DIV then
                                        ds_nb <= e_acc(29) xor ds_s; ds_tr <= '1';
                                    else
                                        ds_nb <= e_acc(34); ds_tr <= e_cnt(0);
                                        if ds_tr = '0' then e_b(32 downto 0) <= signed(resize(ds_q(17 downto 0) & "01", 33)); end if;
                                    end if;
                                    if e_cnt = 0 then x_fin <= '1'; else e_cnt <= e_cnt - 1; end if;
                                    v_done := '0';
                                elsif e_sub = "00" then
                                    e_b <= resize(w_op, 49);                        -- the quotient / root (w_op)
                                    v_aclr := '1'; v_g := '1'; v_c := '0'; x_shl <= '0';
                                    if e_md = MD_DIV then v_i := ds_s; else v_i := '0'; end if;
                                    e_sub <= "10"; v_done := '0';
                                elsif e_sub = "10" then
                                    e_sub <= "01"; v_done := '0';                   -- e_bx takes the result
                                else
                                    v_upd := '1';
                                end if;
                            when others => null;
                        end case;
                      end if;
                        if x_halt = '1' then e_run <= '0'; end if;
                        -- outputs
                        if x_out = '1' then
                            case v_arg(2 downto 0) is
                                when "000"  => e_adr <= unsigned(e_acc(8 downto 0));
                                when "001"  => dt_wa <= (others => '0');
                                when "010"  => dt_we <= '1';            -- the word: e_acc, held through the write
                                when "110"  =>
                                    case v_arg(6 downto 3) is
                                        when "0000" => k_nr  <= unsigned(e_acc(6 downto 0));
                                        when "0010" => k_clo <= unsigned(e_acc(9 downto 0));
                                        when "0011" => k_crg <= unsigned(e_acc(4 downto 0));
                                        when "0100" => k_ck  <= unsigned(e_acc(5 downto 0));
                                        when others => null;
                                    end case;
                                when "111"  => e_x <= unsigned(e_acc(7 downto 0));
                                when others => null;
                            end case;
                        end if;
                        if v_done = '1' then
                            v_fetch := '1';
                            e_ph <= "00";
                        end if;
                end case;
            end if;
            -- the accumulator: clear; clear its upper half for a multiply; or its next value: << 1 (x_shl: left shifts,
            -- DIV, SQRT), the sum >> 1 (x_shr: the multiply's steps, right shifts) or the sum.  Per bit one LUT after
            -- the adder: e_asel (kept) is the bit below in a left shift, else x_shr
            -- (written as enable + reset + one value, a half at a time, so each bit is a flip-flop's enable and
            -- reset pins and one LUT)
            for i in 0 to 47 loop
                if x_shl = '1' then v_nx(i) := e_asel(i);
                elsif e_asel(i) = '1' then v_nx(i) := v_sum(i + 1);
                else v_nx(i) := v_sum(i); end if;
            end loop;
            if x_shl = '1' then v_nx(48) := e_asel(48); else v_nx(48) := v_sum(48); end if;
            if v_aclr = '1' or v_upd = '1' then
                for i in 0 to 23 loop
                    if v_aclr = '1' then e_acc(i) <= '0'; else e_acc(i) <= v_nx(i); end if;
                end loop;
            end if;
            if v_aclr = '1' or v_aclu = '1' or v_upd = '1' then
                for i in 24 to 48 loop
                    if v_aclr = '1' or v_aclu = '1' then e_acc(i) <= '0'; else e_acc(i) <= v_nx(i); end if;
                end loop;
            end if;
            -- the operand register, from registered state only (the multiply's next bit excepted): zero after the
            -- operand clock; the multiply's next step; a compare's next add (b, then -b); else as held
            x_gate <= v_g; x_inv <= v_i; x_cin <= v_c;
            v_gn := x_gate; v_in := x_inv; v_cn := x_cin;
            if e_ph = "01" then
                v_gn := '0'; v_in := '0';
            elsif e_ph = "10" and x_pw = '0' then
                if e_md = MD_MUL then
                    if e_cnt = 0 then v_gn := '0'; else v_gn := v_sum(1); end if;
                    if e_cnt = 1 then v_in := '1'; v_cn := '1'; end if;
                elsif e_md = MD_CMP then
                    if e_sub = "00" then v_gn := '1'; v_in := '0'; v_cn := '0';
                    elsif e_sub = "10" then v_gn := '1'; v_in := '1'; v_cn := '1'; end if;
                end if;
            end if;
            -- (gate off, invert on: ~acc, for NEG / ABS)
            if v_gn = '0' then v_in := '0'; end if;
            if v_neg = '1' then v_in := '1'; v_cn := '1'; end if;
            if v_gn = '1' then
                if v_in = '1' then e_bx <= not e_b; else e_bx <= e_b; end if;
            elsif v_in = '1' then e_bx <= not e_acc;
            else e_bx <= (others => '0'); end if;
            e_ci <= v_cn and (v_gn or v_in);
            -- the microcode read every clock (e_pc holds the next micro-op's address from the operand phase on, so
            -- the word is there when it is taken; IN ROM reads the table at e_adr in its decode clock instead)
            uca_q <= C_HO_UCA(to_integer(e_pc(8 downto 0)));
            ucb_q <= C_HO_UCB(to_integer(e_pc(8 downto 0)));
            e_sel <= std_logic_vector(e_pc(10 downto 9));
            if v_rom = '1' then v_a := e_adr; else v_a := e_pc(8 downto 0); end if;
            ucc_q <= C_HO_UCC(to_integer(v_a));
        end if;
    end process p_eng;

    ---------------------------------------------------------------------------
    -- [B] THE BEAM: a stroke a line
    ---------------------------------------------------------------------------
    p_beam : process(clk)
        variable v_sg   : std_logic;
        variable v_xs, v_ys : signed(22 downto 0);
        variable v_k    : unsigned(1 downto 0);
        variable v_th   : unsigned(19 downto 0);
        function f_shr(v : signed(22 downto 0); k : unsigned(1 downto 0)) return signed is
        begin
            case k is
                when "00"   => return shift_right(v, 5);
                when "01"   => return shift_right(v, 6);
                when "10"   => return shift_right(v, 7);
                when others => return shift_right(v, 8);
            end case;
        end function;
    begin
        if rising_edge(clk) then
            dt_f <= dt_q;
            if s_half = '1' then o_ce <= not o_ce; else o_ce <= '1'; end if;

            case b_st is
                -- the stroke's ellipse: words 5, 0 .. 4 of the record, a slot of 16 clocks each
                when B_LOAD =>
                    b_n <= b_n + 1;
                    case to_integer(b_n(3 downto 0)) is
                        when 0 =>
                            -- the beam moves while the output is blanked
                            if b_n(6 downto 4) = "000" and s_act = '1' then b_n <= b_n; end if;
                            if b_n(6 downto 4) = "000" then dt_ra <= b_base + 5;
                            else dt_ra <= b_base + resize(b_n(6 downto 4), 9) - 1; end if;
                        when 1 =>                               -- the read; never on the clock of a write
                            if dt_we = '1' then b_n <= b_n; end if;
                        when 3 =>
                            l_acc <= resize(signed(dt_f(31 downto 16)), 17);
                            l_d   <= resize(signed(dt_f(15 downto 0)), 17) - resize(signed(dt_f(31 downto 16)), 17);
                            if b_n(6 downto 4) = "000" then
                                b_lvl <= unsigned(dt_f(7 downto 0)); b_cls <= unsigned(dt_f(9 downto 8)); b_sns <= dt_f(10);
                            end if;
                        when 4 =>
                            case to_integer(b_cls) is
                                when 0      => b_r <= "00"; b_inc <= to_unsigned(2608, 12);
                                when 1      => b_r <= b_j(0) & '0'; b_inc <= to_unsigned(1304, 12);
                                when others => b_r <= b_j; b_inc <= to_unsigned(652, 12);
                            end case;
                            if b_q > 0 then l_acc <= l_acc + shift_right(l_d, 2); end if;
                        when 5 =>
                            if s_long = '1' then b_inc <= '0' & b_inc(11 downto 1); end if;
                            if b_q > 1 then l_acc <= l_acc + shift_right(l_d, 2); end if;
                        when 6 => if b_q > 2 then l_acc <= l_acc + shift_right(l_d, 2); end if;
                        when 7 => if b_q > 3 then l_acc <= l_acc + shift_right(l_d, 2); end if;
                        when 8 =>
                            -- odd quarters: cos and sin change places and the oscillators turn the other way
                            case to_integer(b_n(6 downto 4)) is
                                when 1 => b_cx <= l_acc;
                                when 2 => b_cy <= l_acc;
                                when 3 => if b_r(0) = '0' then o_xp <= l_acc & "000000"; else o_xq <= l_acc & "000000"; end if;
                                when 4 => if b_r(0) = '0' then o_xq <= l_acc & "000000"; else o_xp <= l_acc & "000000"; end if;
                                when 5 =>
                                    if b_r(0) = '0' then o_yq <= l_acc & "000000"; o_yp <= (others => '0');
                                    else o_yp <= l_acc & "000000"; o_yq <= (others => '0'); end if;
                                when others => null;
                            end case;
                        when 9 =>
                            b_ph <= b_r & to_unsigned(0, 18);
                            o_ph <= '0';
                            if b_n(6 downto 4) = "101" then
                                b_st <= B_WAIT;
                            end if;
                            if c_nr = 0 then b_n <= (others => '0'); b_st <= B_LOAD; end if;
                        when others => null;
                    end case;
                when B_WAIT =>
                    b_sc <= (others => '0');
                    b_c  <= (others => '0');
                    if s_go = '1' then b_st <= B_SETTLE; end if;
                when B_SETTLE =>
                    b_sc <= b_sc + 1;
                    if b_sc = c_set then b_st <= B_DRAW; end if;
                when B_DRAW =>
                    if o_ce = '1' then
                        b_c  <= b_c + 1;
                        b_ph <= b_ph + resize(b_inc, 20);
                        if b_c = resize(c_run, 10) then b_z <= '1'; end if;
                        if b_c = c_off then b_z <= '0'; end if;
                        -- the oscillators: one half step a clock
                        o_ph <= not o_ph;
                        v_sg := o_ph xor b_r(0);
                        if s_long = '1' then v_k := b_cls + 1; else v_k := b_cls; end if;
                        v_xs := f_shr(o_xq, v_k); v_ys := f_shr(o_yq, v_k);
                        o_xp <= o_xq; o_yp <= o_yq;
                        if v_sg = '1' then
                            o_xq <= o_xp - v_xs; o_yq <= o_yp - v_ys;
                        else
                            o_xq <= o_xp + v_xs; o_yq <= o_yp + v_ys;
                        end if;
                        if b_c = c_end then
                            b_st <= B_LOAD; b_n <= (others => '0');
                            -- the next stroke: of this ring, else of the next ring, else the next strand of the first
                            if (b_cls = 0) or (b_cls = 1 and b_j(0) = '1') or (b_j = 3) then
                                b_j <= "00";
                                if b_ring + 1 >= c_nr then
                                    b_ring <= (others => '0'); b_base <= (others => '0');
                                    if b_q = 4 and s_long = '0' then b_q <= "000";        -- SD: three strands
                                    elsif b_q = 4 then b_q <= "001";
                                    elsif b_q = 3 then b_q <= "000";
                                    else b_q <= b_q + 2; end if;
                                else
                                    b_ring <= b_ring + 1; b_base <= b_base + 6;
                                end if;
                            else
                                b_j <= b_j + 1;
                            end if;
                        end if;
                    end if;
            end case;

            -- 1: the place (u is in o_xp, o_yp on every second step)
            if o_ph = '0' then
                if b_r(1) = '1' then
                    p_x <= resize(b_cx, 18) - resize(o_xp(22 downto 6), 18);
                    p_y <= resize(b_cy, 18) - resize(o_yp(22 downto 6), 18);
                else
                    p_x <= resize(b_cx, 18) + resize(o_xp(22 downto 6), 18);
                    p_y <= resize(b_cy, 18) + resize(o_yp(22 downto 6), 18);
                end if;
            end if;
            p_z1 <= b_z;
            if b_sns = '1' then v_th := b_ph; else v_th := not b_ph; end if;
            p_th <= v_th - s_fpa;
            -- 2: held at the screen's edge, dark outside
            p_on <= p_z1;
            p_bx <= unsigned(p_x(12 downto 0)); p_by <= unsigned(p_y(12 downto 0));
            if p_x(17) = '1' then p_bx <= (others => '0'); p_on <= '0';
            elsif p_x(16 downto 13) /= "0000" then p_bx <= (others => '1'); p_on <= '0'; end if;
            if p_y(17) = '1' then p_by <= (others => '0'); p_on <= '0';
            elsif p_y(16 downto 13) /= "0000" then p_by <= (others => '1'); p_on <= '0'; end if;
            p_dp <= p_th(15 downto 12);
            -- 3: the dashes (9/16 on)
            p_dash <= '1';
            if s_flow = '1' and p_dp >= 9 then p_dash <= '0'; end if;
            p_z2 <= p_on;
            z_g <= (p_z2 and p_dash) & z_g(3 to C_ZLAG - 2);
        end if;
    end process p_beam;

    ---------------------------------------------------------------------------
    -- [B] the beam level: ring x tail x camera, a value every 8 clocks
    ---------------------------------------------------------------------------
    p_level : process(clk)
        variable v_a, v_b : unsigned(8 downto 0);
        variable v_ph : unsigned(7 downto 0);
        variable v_t  : unsigned(3 downto 0);
        variable v_s0, v_s1 : unsigned(7 downto 0);
        variable v_ct : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            -- the camera at the beam's place, and its weight: 255 - K6 (15 - T) / 4
            cam_ra <= p_by(12 downto 7) & p_bx(12 downto 6);
            z_t <= not unsigned(cam_q);
            v_s0 := (others => '0'); v_s1 := (others => '0');
            if z_t(0) = '1' then v_s0 := v_s0 + resize(k_ck, 8); end if;
            if z_t(1) = '1' then v_s0 := v_s0 + shift_left(resize(k_ck, 8), 1); end if;
            if z_t(2) = '1' then v_s1 := v_s1 + resize(k_ck, 8); end if;
            if z_t(3) = '1' then v_s1 := v_s1 + shift_left(resize(k_ck, 8), 1); end if;
            v_ct := resize(v_s0, 10) + shift_left(resize(v_s1, 10), 2);
            z_w <= not v_ct(9 downto 2);
            -- the comet: a head four times as fast as the dashes, a sixteenth of a turn on from ring to ring
            if b_sns = '1' then v_ph := b_ph(19 downto 12); else v_ph := not b_ph(19 downto 12); end if;
            b_head <= s_fpa(17 downto 11) + (b_ring(3 downto 0) & "000");
            z_tail <= (others => '1');
            if s_comet = '1' then z_tail <= v_ph - (b_head & '0'); end if;
            z_n <= z_n + 1;
            v_a := resize(za_h, 9); if za_l(0) = '1' then v_a := resize(za_h, 9) + resize(za_m, 9); end if;
            v_b := resize(zb_h, 9); if zb_l(0) = '1' then v_b := resize(zb_h, 9) + resize(zb_m, 9); end if;
            if z_n = 7 then
                za_h <= (others => '0'); za_l <= z_tail; za_m <= b_lvl;
                zb_h <= (others => '0'); zb_l <= v_a(8 downto 1); zb_m <= z_w;
                z_v  <= v_b(8 downto 1);
            else
                za_h <= v_a(8 downto 1); za_l <= '0' & za_l(7 downto 1);
                zb_h <= v_b(8 downto 1); zb_l <= '0' & zb_l(7 downto 1);
            end if;
            z_o <= (others => '0');
            if z_g(C_ZLAG - 1) = '1' then z_o <= z_v; end if;
        end if;
    end process p_level;

    beam : entity work.xyb_beam
        generic map (G_ZLAG => C_ZLAG)
        port map (clk => clk, sd => s_sd, cb_r => s_cbr, long => s_long, act => s_act, inj => s_inj,
                  x => p_bx, y => p_by, z => z_o, o_r => q_r, o_g => q_g, o_b => q_b);
    data_out.r <= std_logic_vector(q_r) when q_av = '1' else (others => '0');
    data_out.g <= std_logic_vector(q_g) when q_av = '1' else (others => '0');
    data_out.b <= std_logic_vector(q_b) when q_av = '1' else (others => '0');
    data_out.avid <= q_av;

    ---------------------------------------------------------------------------
    -- [S] CAMERA (green only: right for RGB and for a player that sends YCbCr) or the Osc's drifting diamonds:
    -- the middle square of the picture, one-pole smoothed along the line, 128 x 64 cells (a cell's last line stays)
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_xa, v_ya : unsigned(10 downto 0);
        variable v_d : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            case to_integer(s_fmt) is
                when 0      => c_x0 <= to_unsigned(90, 9);  c_wd <= to_unsigned(540, 11);
                when 1      => c_x0 <= to_unsigned(280, 9); c_wd <= to_unsigned(720, 11);
                when others => c_x0 <= to_unsigned(420, 9); c_wd <= to_unsigned(1080, 11);
            end case;
            s_avq <= data_in.avid;
            c_e <= '0' & c_e(0 to 4);
            -- columns: 128 steps over the square's width
            if data_in.avid = '0' then
                c_xc <= (others => '0'); c_xa <= (others => '0'); c_col <= (others => '0'); c_in <= '1';
            elsif c_xc /= c_x0 then
                c_xc <= c_xc + 1;
            elsif c_in = '1' then
                v_xa := c_xa + 128;
                if v_xa >= c_wd then
                    c_xa <= v_xa - c_wd;
                    c_e(0) <= '1';
                    c_col <= c_col + 1;
                    if c_col = 127 then c_in <= '0'; end if;
                else
                    c_xa <= v_xa;
                end if;
            end if;
            -- rows: 64 over the field's lines
            if s_zgo = '1' then
                c_lh <= c_ln; c_ln <= (others => '0'); c_ya <= (others => '0'); c_row <= (others => '0');
            elsif data_in.avid = '0' and s_avq = '1' then
                c_ln <= c_ln + 1;
                v_ya := c_ya + 64;
                if v_ya >= c_lh then
                    c_ya <= v_ya - c_lh;
                    if c_row /= 63 then c_row <= c_row + 1; end if;
                else
                    c_ya <= v_ya;
                end if;
            end if;
            -- the sample
            s_ox <= shift_left(resize(c_col, 8), 2) + s_ota(14 downto 7);
            s_oy <= shift_left(resize(c_row, 8), 3) + s_ota(15 downto 8);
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
                s_cmin <= (others => '1'); s_cmax <= (others => '0');
            elsif c_e(1) = '1' then
                if c_c < s_cmin then s_cmin <= c_c; end if;
                if c_c > s_cmax then s_cmax <= c_c; end if;
            end if;
            if c_c > k_clo(9 downto 2) then c_v <= c_c - k_clo(9 downto 2); else c_v <= (others => '0'); end if;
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
            if c_s0(12 downto 6) + shift_right(shift_left(resize(c_p2, 13), 4), 6) > 15 then
                cam_wd <= "1111";
            else
                cam_wd <= std_logic_vector(resize(c_s0(12 downto 6) + shift_right(shift_left(resize(c_p2, 13), 4), 6), 4));
            end if;
        end if;
    end process p_src;
end architecture hopf_xyz;
