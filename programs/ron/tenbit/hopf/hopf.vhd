-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Hopf v0.1.0 -- Tenbit: the Hopf fibration.  Exact linked circles, the fibres of S^3 over points of a base
-- sphere, turned in four dimensions and projected stereographically: nested tori woven from rings in the
-- classic colouring.  The camera engraves itself as line weight.
--
--   K1  Mode       Torus / Nested / Fibonacci / Meridian / Spiral / Figure-8 / Links / Villarceau
--   K2  Fibers     24 .. 85 rings            K3  Spread     how far the base points spread
--   K4  Thickness  hairlines .. fat tubes    K5  View       side-on .. down the axis, closing in
--   K6  Camera     line weight from the picture (0 = the black-input picture)
--   S7  Palette    Spectrum / Ice            S8  Band       Rings / Ribbons
--   S9  Draw       Light / Ink               S10 Flow       Off / On (dashes streaming along every ring)
--   S11 Source     Video / Osc               P12 TURN       the 4-D rotation, 0 .. 90 degrees
--
-- Engine:
--   per field: an accumulator machine (49-bit accumulator, 256 x 32 register file, serial 24 x 24 multiply with
--     a post-shift, restoring divide and square root, MIN / MAX / CLS, indexed operands, a two-deep return
--     stack; hopf.py assembles the microprogram and emulates it exactly).  Per ring it turns the fibre's two
--     4-D vectors through the field's projective map and writes the exact screen conic in line form (centre,
--     half-height, slope, half-width coefficient) for the ring's two ellipses (the tube's outer and inner, or
--     the ribbon's two fibres), its colour deposits and the dash sense: six words, 85 records a bank.  It runs
--     as long as it needs (one field at HD, several at SD) and the ring-table banks swap when it has finished.
--   per line (the next row while the current one shows): ring slots of 16 clocks, one ellipse a half slot
--     through one datapath: P = (h - Y)(h + Y) (radix-4 Booth, 8 steps), R = sqrt(P) (two interleaved root
--     units, a bit a clock), g R and k |Y| (Booth), the four ends x = cx + k Y -+ g R, the XOR of the two chords
--     (one sort), the two bands, the camera's weight F at each band centre scaling the band about its centre,
--     the dashes, and four edges a ring (each split across two cells by its eighth: luma into 2-px cells,
--     chroma into 8-px cells) through two read-modify-write units.  nr + 4 slots a line: 85 rings take 1424 of
--     HD's 2200 clocks; SD draws at most 44 rings (768 of its 858).
--   per pixel: the luma cell sums (0.75 / 0.25 between cells), tone E = exp(-1.2 L) (table + interpolation),
--     the chroma of each 8-px cell divided by its luma (the hue), times min(1 - E, 2E); Light = 1 - E over a
--     navy black, Ink = paper x E.  Output conditioning (chroma [1 2 2 2 2 2 2 2 1]/16, luma [1 2 1]/4 and
--     13/16) and the blanking gate.  Generated avid (parity-locked); one latency, 36; virtual 1080-line
--     coordinates; the motion in real time from the timing ID.  Colours in the hardware convention (U = Cr).
--   camera: luma (or the Osc lattice) -> a horizontal one-pole -> 8-px cells -> the field's auto-range ->
--     1.8 x^1.3 -> the weight F = 1 + K6 (T - 1) -> a vertical slew in the cell store.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.hopf_pkg.all;
use work.all;

architecture hopf of program_top is
    constant C_LAT : integer := 36;   -- = processing_delay_clks (the syncs; the picture's own avid is av(C_AV))
    constant C_AV  : integer := 30;   -- generated avid (6 after the source's) + 30 = the source avid + 36

    -- timing-ID tables: virtual lines a real line (Q8); half virtual px a real px; 2^-14 s ticks a field; the
    -- Osc lattice's row step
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
    function f_vstep_x(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 4 | 8 | 12 => return to_unsigned(4, 3);
            when 5 | 6 | 14     => return to_unsigned(3, 3);
            when others         => return to_unsigned(2, 3);
        end case;
    end function;
    function f_tick(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 8 | 12 | 5 | 1 => return to_unsigned(328, 10);
            when 7              => return to_unsigned(546, 10);
            when 13             => return to_unsigned(547, 10);
            when 11             => return to_unsigned(655, 10);
            when 3 | 9          => return to_unsigned(683, 10);
            when others         => return to_unsigned(273, 10);
        end case;
    end function;
    -- per field: the dash phase step (tick x 4.4375) and the Osc drift step (tick x 0.9375)
    function f_fpi(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 8 | 12 | 5 | 1 => return to_unsigned(1455, 12);
            when 7              => return to_unsigned(2422, 12);
            when 13             => return to_unsigned(2427, 12);
            when 11             => return to_unsigned(2906, 12);
            when 3 | 9          => return to_unsigned(3030, 12);
            when others         => return to_unsigned(1211, 12);
        end case;
    end function;
    function f_oti(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 8 | 12 | 5 | 1 => return to_unsigned(308, 10);
            when 7              => return to_unsigned(512, 10);
            when 13             => return to_unsigned(513, 10);
            when 11             => return to_unsigned(615, 10);
            when 3 | 9          => return to_unsigned(641, 10);
            when others         => return to_unsigned(256, 10);
        end case;
    end function;
    function f_oys(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(195, 8);
            when 4          => return to_unsigned(99, 8);
            when 8          => return to_unsigned(165, 8);
            when 12         => return to_unsigned(82, 8);
            when 5 | 6 | 14 => return to_unsigned(66, 8);
            when 1 | 2 | 10 => return to_unsigned(88, 8);
            when others     => return to_unsigned(44, 8);
        end case;
    end function;
    function f_tri7(v : unsigned(7 downto 0)) return unsigned is
    begin
        if v(7) = '1' then return not v(6 downto 0); else return v(6 downto 0); end if;
    end function;
    -- saturate to 16 bits signed
    function f_sat16(v : signed) return signed is
        variable r : signed(15 downto 0);
    begin
        if v > 32767 then r := to_signed(32767, 16);
        elsif v < -32768 then r := to_signed(-32768, 16);
        else r := resize(v, 16); end if;
        return r;
    end function;
    -- d x (4 - f) in one adder (d: 9-bit signed; the chroma's quarters)
    function f_m4(d : signed(8 downto 0); f : unsigned(1 downto 0)) return signed is
        variable a, b : signed(10 downto 0);
    begin
        b := (others => '0');
        case to_integer(f) is
            when 0      => a := shift_left(resize(d, 11), 2);
            when 1      => a := shift_left(resize(d, 11), 1); b := resize(d, 11);
            when 2      => a := shift_left(resize(d, 11), 1);
            when others => a := resize(d, 11);
        end case;
        return a + b;
    end function;
    -- d x (8 - f) in one adder (d: 9-bit signed)
    function f_m8(d : signed(8 downto 0); f : unsigned(2 downto 0)) return signed is
        variable a, b : signed(12 downto 0);
        variable c    : std_logic;
        variable t    : signed(13 downto 0);
    begin
        a := resize(d, 13); b := (others => '0'); c := '0';
        case to_integer(f) is
            when 0 => a := shift_left(resize(d, 13), 3);
            when 1 => a := shift_left(resize(d, 13), 3); b := not resize(d, 13); c := '1';
            when 2 => a := shift_left(resize(d, 13), 2); b := shift_left(resize(d, 13), 1);
            when 3 => a := shift_left(resize(d, 13), 2); b := resize(d, 13);
            when 4 => a := shift_left(resize(d, 13), 2);
            when 5 => a := shift_left(resize(d, 13), 1); b := resize(d, 13);
            when 6 => a := shift_left(resize(d, 13), 1);
            when others => a := resize(d, 13);
        end case;
        t := (a & '1') + (b & c);
        return t(13 downto 1);
    end function;
    -- radix-4 partial product of g by a digit (0, g, 2g, 3g)
    function f_pp(dg : unsigned(1 downto 0); g : unsigned(4 downto 0); g3 : unsigned(6 downto 0)) return unsigned is
    begin
        case dg is
            when "01"   => return resize(g, 7);
            when "10"   => return shift_left(resize(g, 7), 1);
            when "11"   => return g3;
            when others => return to_unsigned(0, 7);
        end case;
    end function;

    attribute no_rw_check : boolean;

    ---------------------------------------------------------------------------
    -- [A] timing / zone / width / switches / field constants
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_ys   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_xs   : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_tick : unsigned(9 downto 0) := to_unsigned(273, 10);
    signal s_fpi  : unsigned(11 downto 0) := to_unsigned(1211, 12);
    signal s_oti  : unsigned(9 downto 0) := to_unsigned(256, 10);
    signal s_oys  : unsigned(7 downto 0) := to_unsigned(44, 8);
    signal s_sd   : std_logic := '0';
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(11 downto 0) := (others => '0');
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);
    signal s_whalf : unsigned(9 downto 0) := to_unsigned(960, 10);
    signal s_ncm  : unsigned(7 downto 0) := to_unsigned(239, 8);       -- the last camera cell
    signal s_tm   : unsigned(15 downto 0) := (others => '0');          -- 2^-14 s ticks (the engine's clock)
    signal s_fpa  : unsigned(15 downto 0) := (others => '0');          -- the dash phase (Q8 of a dash, Q8)
    signal s_ota  : unsigned(15 downto 0) := (others => '0');          -- the Osc drift (60 a second, Q8)
    signal s_bank : std_logic := '0';                                   -- the ring-table bank the engine writes
    signal s_flow, s_osc : std_logic := '0';
    signal e_ice, e_rib, e_ink : std_logic := '0';                      -- latched at the engine's start
    signal c_ink  : std_logic := '0';                                   -- the drawn bank's
    signal c_nr   : unsigned(6 downto 0) := (others => '0');
    signal c_camh, c_caml : unsigned(9 downto 0) := (others => '0');
    signal c_crg3 : unsigned(17 downto 0) := (others => '0');
    signal c_ck3  : unsigned(7 downto 0) := (others => '0');
    signal c_fk   : unsigned(13 downto 0) := to_unsigned(8192, 14);

    -- [A] generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(4 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_start, g_pre : std_logic := '0';

    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_hsync_sr : t_bit_shift := (others => '1');
    signal s_vsync_sr : t_bit_shift := (others => '1');
    signal s_field_sr : t_bit_shift := (others => '1');
    signal av : std_logic_vector(0 to C_LAT) := (others => '0');   -- av(k) = the generated avid k clocks back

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
    signal k_crg  : unsigned(15 downto 0) := (others => '0');
    signal k_ck   : unsigned(5 downto 0) := (others => '0');

    -- [C][L] ring table: two banks of 512 words; the engine writes bank s_bank, the line engine reads the other
    type t_dt is array (0 to 1023) of std_logic_vector(31 downto 0);
    signal dt_ram : t_dt := (others => (others => '0'));
    attribute no_rw_check of dt_ram : signal is true;
    signal dt_we  : std_logic := '0';
    signal dt_wa  : unsigned(8 downto 0) := (others => '0');
    signal dt_wd  : std_logic_vector(31 downto 0);                       -- = e_acc (31:0): unchanged through the write
    signal dt_q, dt_f : std_logic_vector(31 downto 0) := (others => '0');
    signal dt_ra  : unsigned(8 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- [L] line engine (16-clock slots; ring s's front end runs in slot s, see p_line)
    signal e_kick : std_logic := '0';
    signal e_lrun : std_logic := '0';
    signal e_last, e_vin : std_logic := '0';                            -- the slot is the loop's last; its ring is drawn
    signal e_t    : unsigned(11 downto 0) := (others => '0');          -- 16 slot + clock
    signal e_jb   : unsigned(8 downto 0) := (others => '0');            -- 6 x slot
    signal e_y8   : unsigned(19 downto 0) := (others => '0');           -- the row being prepared, virtual y Q8
    signal e_yq   : signed(15 downto 0) := (others => '0');             -- the same, Q2
    signal e_lpar : std_logic := '0';                                   -- its cell bank
    signal e_off  : signed(5 downto 0) := (others => '0');              -- the table word of the next clock
    -- front end (PRE + M1), one ellipse a half slot
    signal a_y1, a_y : signed(16 downto 0) := (others => '0');
    signal a_h    : signed(15 downto 0) := (others => '0');
    signal a_a, a_b : signed(17 downto 0) := (others => '0');
    signal a_pr   : std_logic_vector(1 downto 0) := "00";
    type t_pr is array (0 to 2) of std_logic_vector(1 downto 0);
    signal prq    : t_pr := (others => "00");
    signal vq     : std_logic_vector(0 to 2) := (others => '0');
    -- M1: P = a b (radix-4 Booth, 8 digits)
    signal m1_hi  : signed(18 downto 0) := (others => '0');
    signal m1_lo  : unsigned(15 downto 0) := (others => '0');
    signal m1_a   : signed(15 downto 0) := (others => '0');
    signal m1_pm  : std_logic := '0';
    -- SQ: R = sqrt(P) (a root bit a clock, 16 steps; unit = the ellipse's parity)
    type t_u32x2 is array (0 to 1) of unsigned(31 downto 0);
    type t_u18x2 is array (0 to 1) of unsigned(17 downto 0);
    type t_u16x2 is array (0 to 1) of unsigned(15 downto 0);
    signal q_rad  : t_u32x2 := (others => (others => '0'));
    signal q_rem  : t_u18x2 := (others => (others => '0'));
    signal q_root : t_u16x2 := (others => (others => '0'));
    signal r_h    : unsigned(15 downto 0) := (others => '0');
    -- back end (ellipse k - 3: Y again, the dashes, M2)
    signal b_y1, b_y : signed(16 downto 0) := (others => '0');
    signal b_h1   : unsigned(13 downto 0) := (others => '0');
    signal b_sense : std_logic := '0';
    signal b_q    : unsigned(7 downto 0) := (others => '0');
    signal b_on, onq : std_logic_vector(1 downto 0) := "11";
    -- M2: unit 0 = g R, unit 1 = k |Y| (radix-4 Booth)
    type t_s20x2 is array (0 to 1) of signed(19 downto 0);
    type t_s18x2 is array (0 to 1) of signed(17 downto 0);
    signal m2_hi  : t_s20x2 := (others => (others => '0'));
    signal m2_lo  : t_u16x2 := (others => (others => '0'));
    signal m2_a   : t_s18x2 := (others => (others => '0'));
    signal m2_pm  : std_logic_vector(1 downto 0) := "00";
    signal m2_neg : std_logic := '0';
    signal r_s    : unsigned(20 downto 0) := (others => '0');
    signal r_ky   : signed(21 downto 0) := (others => '0');
    signal r_kn   : std_logic := '0';
    -- the ends (ellipse k - 5), the sort, the bands
    signal b_cx   : signed(17 downto 0) := (others => '0');
    signal x_m    : signed(21 downto 0) := (others => '0');
    signal x_1l, x_1r, x_2l, x_2r : signed(15 downto 0) := (others => '0');
    signal x_e0, x_hl, x_lr, x_e3, x_e1, x_e2 : signed(15 downto 0) := (others => '0');
    signal x_live : std_logic_vector(1 downto 0) := "00";
    signal bd_cs0, bd_cs1 : signed(16 downto 0) := (others => '0');       -- 2 x the band's centre
    signal bd_d0, bd_d1 : unsigned(15 downto 0) := (others => '0');       -- its width
    signal bd_on  : std_logic_vector(1 downto 0) := "00";
    signal le_ra  : unsigned(7 downto 0) := (others => '0');
    -- CS: d' = d F >> 7 (radix 4, 4 steps a band)
    signal cs_hi  : unsigned(18 downto 0) := (others => '0');
    signal cs_lo  : unsigned(7 downto 0) := (others => '0');
    signal cs_a, cs_a3 : unsigned(17 downto 0) := (others => '0');
    signal cs_p   : unsigned(17 downto 0) := (others => '0');
    -- the band's two edges
    signal ed_l, ed_r : signed(17 downto 0) := (others => '0');
    signal ed_on  : std_logic := '0';
    signal dp_w5  : std_logic_vector(23 downto 0) := (others => '0');
    -- DS1: the edge decoded (cells, eighths, the first part's products)
    signal dq_c   : signed(14 downto 0) := (others => '0');
    signal dq_cu  : signed(12 downto 0) := (others => '0');
    signal dq_my  : signed(12 downto 0) := (others => '0');
    signal dq_mu, dq_mv : signed(10 downto 0) := (others => '0');
    signal dq_dy, dq_du, dq_dv : signed(8 downto 0) := (others => '0');
    signal dq_sg, dq_on : std_logic := '0';
    -- DS2: the deposit of this clock (two apart; its value follows a clock after its cell)
    signal dy_v, dy_s : std_logic := '0';
    signal dy_a   : unsigned(9 downto 0) := (others => '0');
    signal dy_m   : unsigned(7 downto 0) := (others => '0');
    signal du_v, du_s : std_logic := '0';
    signal du_a   : unsigned(7 downto 0) := (others => '0');
    signal du_d   : std_logic_vector(15 downto 0) := (others => '0');
    -- read-modify-write units (deposits two clocks apart: forwarded from the one before)
    signal uy_v1, uy_v2, uy_v3 : std_logic := '0';
    signal uy_a1, uy_a2, uy_a3 : unsigned(9 downto 0) := (others => '0');
    signal uy_mf  : std_logic := '0';
    signal uy_qf, uy_wd, uy_wd2 : unsigned(11 downto 0) := (others => '0');
    signal uy_wa  : unsigned(9 downto 0) := (others => '0');
    signal uy_we  : std_logic := '0';
    signal uu_v1, uu_v2, uu_v3 : std_logic := '0';
    signal uu_a1, uu_a2, uu_a3 : unsigned(7 downto 0) := (others => '0');
    signal uu_mf  : std_logic := '0';
    signal uu_qf, uu_wd, uu_wd2 : std_logic_vector(15 downto 0) := (others => '0');
    signal uu_wa  : unsigned(7 downto 0) := (others => '0');
    signal uu_we  : std_logic := '0';
    signal z_ph   : std_logic := '0';                                   -- the zone's clearing pass of the stale bank


    -- [D] cell buffers: luma 2 x 1024 x 12 (2-px cells), chroma 2 x 256 x 16 (8-px cells: U 15:8, V 7:0)
    type t_cy is array (0 to 1023) of std_logic_vector(11 downto 0);
    signal cy0, cy1 : t_cy := (others => (others => '0'));
    attribute no_rw_check of cy0 : signal is true;
    attribute no_rw_check of cy1 : signal is true;
    signal cy0_ra, cy1_ra, cy0_wa, cy1_wa : unsigned(9 downto 0);
    signal cy0_wd, cy1_wd : std_logic_vector(11 downto 0);
    signal cy0_we, cy1_we : std_logic;
    signal cy0_q, cy1_q : std_logic_vector(11 downto 0) := (others => '0');
    type t_cu is array (0 to 255) of std_logic_vector(15 downto 0);
    signal cu0, cu1 : t_cu := (others => (others => '0'));
    attribute no_rw_check of cu0 : signal is true;
    attribute no_rw_check of cu1 : signal is true;
    signal cu0_ra, cu1_ra, cu0_wa, cu1_wa : unsigned(7 downto 0);
    signal cu0_wd, cu1_wd : std_logic_vector(15 downto 0);
    signal cu0_we, cu1_we : std_logic;
    signal cu0_q, cu1_q : std_logic_vector(15 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- [S] camera (CE = the clock after a cell's end; the units load at CE + 1, + 8, + 13)
    signal s_ox, s_oy : unsigned(15 downto 0) := (others => '0');
    signal s_lin : unsigned(7 downto 0) := (others => '0');
    signal s_lav, s_lav2 : std_logic := '0';
    signal s_col, s_lc, s_lc2 : unsigned(10 downto 0) := (others => '0');
    signal s_bx  : unsigned(10 downto 0) := (others => '0');            -- the cell's box sum
    signal s_ce  : std_logic_vector(0 to 20) := (others => '0');
    signal s_hc  : unsigned(7 downto 0) := (others => '0');
    signal s_cmin : unsigned(7 downto 0) := (others => '1');
    signal s_cmax : unsigned(7 downto 0) := (others => '0');
    signal c_v   : signed(10 downto 0) := (others => '0');
    signal c1_hi : unsigned(18 downto 0) := (others => '0');
    signal c1_lo : unsigned(9 downto 0) := (others => '0');
    signal c1_neg : std_logic := '0';
    signal c2_x, c2_t : unsigned(7 downto 0) := (others => '0');
    signal s_cri : unsigned(7 downto 0) := (others => '0');             -- the cell counter (store reads)
    signal c3_hi : unsigned(9 downto 0) := (others => '0');
    signal c3_lo : unsigned(7 downto 0) := (others => '0');
    signal s_ft  : unsigned(7 downto 0) := to_unsigned(128, 8);
    type t_lb is array (0 to 255) of std_logic_vector(15 downto 0);
    signal lb : t_lb := (others => x"2000");
    attribute no_rw_check of lb : signal is true;
    signal lb_ra : unsigned(7 downto 0);
    signal s_lb_wa, s_cra : unsigned(7 downto 0) := (others => '0');
    signal s_lb_wd : std_logic_vector(15 downto 0) := x"2000";
    signal s_lb_we, s_crd : std_logic := '0';
    signal lb_q  : std_logic_vector(15 downto 0) := x"2000";
    signal s_cold : unsigned(13 downto 0) := (others => '0');
    signal s_cfirst, s_cseen : std_logic := '0';

    ---------------------------------------------------------------------------
    -- [P] pixel path (stage k = the pixel whose generated avid is av(k); T0 = the first av(0) clock)
    signal p_run, p_ph, p_upd, p_cwe : std_logic := '0';
    signal p_cap  : std_logic;
    signal p_rc, p_cwa : unsigned(9 downto 0) := (others => '0');        -- luma cell read pointer
    signal p_yq   : unsigned(11 downto 0) := (others => '0');
    signal p_s, p_s1, p_s2 : unsigned(11 downto 0) := (others => '0');  -- S[c + 1], S[c], S[c - 1]
    signal p_bc   : unsigned(2 downto 0) := (others => '0');
    signal p_ta   : unsigned(7 downto 0) := (others => '0');
    signal p_f4, p_f5, p_f6 : unsigned(1 downto 0) := (others => '0');
    signal t_q    : std_logic_vector(15 downto 0) := (others => '0');
    signal p_e0   : unsigned(9 downto 0) := (others => '0');
    signal p_de   : unsigned(5 downto 0) := (others => '0');
    signal p_e    : unsigned(9 downto 0) := (others => '0');
    type t_u10 is array (natural range <>) of unsigned(9 downto 0);
    type t_u8 is array (natural range <>) of unsigned(7 downto 0);
    signal p_ed   : t_u8(8 to 19) := (others => (others => '0'));        -- E (8 bits) along the stages
    signal p_s8   : unsigned(11 downto 0) := (others => '0');
    signal p_ucap : std_logic;
    signal p_uupd, p_uw1, p_uwe : std_logic := '0';
    signal p_uwa0, p_uwa1, p_uwa : unsigned(7 downto 0) := (others => '0');
    signal p_uq   : std_logic_vector(15 downto 0) := (others => '0');
    signal p_su, p_sv, p_au, p_av : unsigned(7 downto 0) := (others => '0');
    signal p_sgu, p_sgv, p_zu, p_zv : std_logic := '0';
    signal dv_rU, dv_rV : unsigned(11 downto 0) := (others => '0');
    signal dv_d   : unsigned(11 downto 0) := (others => '0');            -- the cell's luma S8
    signal dv_qU, dv_qV : unsigned(5 downto 0) := (others => '0');
    signal dv_tU, dv_tV, dv_sU, dv_sV, dv_zU, dv_zV : std_logic := '0';
    signal p_rU, p_rV : unsigned(5 downto 0) := (others => '0');        -- the cell's hue magnitude
    signal p_rsU, p_rsV : std_logic := '0';
    signal p_g    : unsigned(4 downto 0) := (others => '0');            -- min(1 - E, 2E) / 8, stage 16
    signal p_g17  : unsigned(4 downto 0) := (others => '0');
    signal p_g3   : unsigned(6 downto 0) := (others => '0');
    signal p_q17U, p_q17V : unsigned(5 downto 0) := (others => '0');
    signal p_n17U, p_n17V, p_n18U, p_n18V, p_n19U, p_n19V, p_n20U, p_n20V : std_logic := '0';
    signal p_a18U, p_a18V : unsigned(8 downto 0) := (others => '0');
    signal p_b18U, p_b18V : unsigned(6 downto 0) := (others => '0');
    signal p_m19U, p_m19V : unsigned(10 downto 0) := (others => '0');
    signal p_v19  : unsigned(9 downto 0) := (others => '0');
    signal p_cu20, p_cv20 : unsigned(8 downto 0) := (others => '0');
    signal p_ya20 : unsigned(9 downto 0) := (others => '0');
    signal p_yb20 : unsigned(6 downto 0) := (others => '0');
    signal p_ub20, p_vb20 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal p_y21, p_u21, p_v21 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal p_lt   : std_logic := '1';

    -- [F] output conditioning (fountain's stage names; here they run 6 later: s_*16 holds the pixel of av(22))
    signal yd : t_u10(1 to 5) := (others => to_unsigned(64, 10));
    type t_cr is array (0 to 7) of std_logic_vector(13 downto 0);       -- U, V 7 bits each
    signal s_cr : t_cr := (others => "10000001000000");
    signal s_bah : std_logic_vector(7 downto 0) := (others => '0');
    signal s_bau, s_bav, s_baud, s_bavd : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y16, s_u16, s_v16 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y17, s_y18, s_u18, s_v18 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y20, s_y21 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u20, s_v20, s_u21, s_v21 : unsigned(9 downto 0) := to_unsigned(512, 10);

begin
    ---------------------------------------------------------------------------
    -- block RAMs (each in its own process: one write, one registered read)
    ---------------------------------------------------------------------------
    p_dtram : process(clk)
    begin
        if rising_edge(clk) then
            dt_q <= dt_ram(to_integer((not s_bank) & dt_ra));
            if dt_we = '1' then dt_ram(to_integer(s_bank & dt_wa)) <= dt_wd; end if;
        end if;
    end process p_dtram;

    p_cy0 : process(clk)
    begin
        if rising_edge(clk) then
            cy0_q <= cy0(to_integer(cy0_ra));
            if cy0_we = '1' then cy0(to_integer(cy0_wa)) <= cy0_wd; end if;
        end if;
    end process p_cy0;
    p_cy1 : process(clk)
    begin
        if rising_edge(clk) then
            cy1_q <= cy1(to_integer(cy1_ra));
            if cy1_we = '1' then cy1(to_integer(cy1_wa)) <= cy1_wd; end if;
        end if;
    end process p_cy1;
    p_cu0 : process(clk)
    begin
        if rising_edge(clk) then
            cu0_q <= cu0(to_integer(cu0_ra));
            if cu0_we = '1' then cu0(to_integer(cu0_wa)) <= cu0_wd; end if;
        end if;
    end process p_cu0;
    p_cu1 : process(clk)
    begin
        if rising_edge(clk) then
            cu1_q <= cu1(to_integer(cu1_ra));
            if cu1_we = '1' then cu1(to_integer(cu1_wa)) <= cu1_wd; end if;
        end if;
    end process p_cu1;

    p_lbram : process(clk)
    begin
        if rising_edge(clk) then
            lb_q <= lb(to_integer(lb_ra));
            if s_lb_we = '1' then lb(to_integer(s_lb_wa)) <= s_lb_wd; end if;
        end if;
    end process p_lbram;
    dt_wd <= std_logic_vector(e_acc(31 downto 0));
    -- the camera's own read has the port (slot clock 1); the line engine reads on clocks 7 and 0
    lb_ra <= s_cra when s_crd = '1' else le_ra;

    p_tone : process(clk)
    begin
        if rising_edge(clk) then
            t_q <= C_HO_TONE(to_integer(p_ta));
        end if;
    end process p_tone;

    ---------------------------------------------------------------------------
    -- [A] TIMING + SWITCHES + FIELD CONSTANTS
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
    begin
        if rising_edge(clk) then
            s_tid  <= registers_in(8)(3 downto 0);
            s_ys   <= f_vstep_y(s_tid);
            s_xs   <= f_vstep_x(s_tid);
            s_tick <= f_tick(s_tid);
            s_fpi  <= f_fpi(s_tid);
            s_oti  <= f_oti(s_tid);
            s_oys  <= f_oys(s_tid);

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

            if s_zgo = '1' then
                s_w <= s_wmax; s_wmax <= (others => '0');
                if s_xs = 4 then s_sd <= '1'; else s_sd <= '0'; end if;
                -- real time: the engine's tick clock, the dash phase (1 / 0.9 s a dash: x 4.4375), the Osc drift
                -- (60 a second: x 0.9375)
                s_tm  <= s_tm + resize(s_tick, 16);
                s_fpa <= s_fpa + resize(s_fpi, 16);
                s_ota <= s_ota + resize(s_oti, 16);
                s_flow <= registers_in(6)(3);
                s_osc  <= registers_in(6)(4);
                -- the camera's range over the last field (IN CAM: hi x 4 << 16 | lo x 4)
                c_camh <= s_cmax & "00"; c_caml <= s_cmin & "00";
                -- the engine has finished: its bank becomes the drawn one, with its field constants
                if e_run = '0' then
                    s_bank <= not s_bank;
                    -- (SD's 858-clock line holds 44 rings + 4 slots: the microcode scales K2 there, this is a guard)
                    if s_sd = '1' and k_nr > 44 then c_nr <= to_unsigned(44, 7); else c_nr <= k_nr; end if;
                    c_ink <= e_ink;
                end if;
            end if;
            s_whalf <= s_w(10 downto 1);
            s_ncm   <= resize(s_w(11 downto 3), 8) - 1;
            -- (the camera's range and strength are used as the engine writes them: the store's slew hides the step)
            c_crg3  <= resize(k_crg, 18) + shift_left(resize(k_crg, 18), 1);
            c_ck3   <= resize(k_ck, 8) + shift_left(resize(k_ck, 8), 1);
            c_fk    <= shift_left(resize(to_unsigned(64, 7) - resize(k_ck, 7), 14), 7);   -- 8192 - 128 CK
            p_lt    <= not c_ink;

            s_hsync_sr(0) <= data_in.hsync_n; s_vsync_sr(0) <= data_in.vsync_n;
            s_field_sr(0) <= data_in.field_n;
            for i in 1 to C_LAT - 1 loop
                s_hsync_sr(i) <= s_hsync_sr(i - 1); s_vsync_sr(i) <= s_vsync_sr(i - 1);
                s_field_sr(i) <= s_field_sr(i - 1);
            end loop;
            av(1 to C_LAT) <= av(0 to C_LAT - 1);
        end if;
    end process p_ctrl;
    av(0) <= g_avid;

    ---------------------------------------------------------------------------
    -- [A] Generated avid (parity-locked: it starts 6 clocks after the source's
    -- first avid sample, 7 on a line whose hsync parity differs; field-latched
    -- width).  The output avid is this one + C_AV = the source avid + C_LAT.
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
    -- two clocks before the generated avid: the pixel side's first cell read
    g_pre   <= '1' when (g_sel = '0' and g_rsr(2) = '1') or (g_sel = '1' and g_rsr(3) = '1') else '0';

    ---------------------------------------------------------------------------
    -- [C] THE PER-FIELD ENGINE.  Three clocks per micro-op (ROM word -> RF read,
    -- operand, execute); MUL is a serial 24 x 24 shift-add with a post-shift
    -- (right shifts run through the adder too), DIV a 47-step restoring quotient
    -- and SQRT an 18-pair restoring root on the shared remainder unit (its next
    -- bit, subtrahend and trial flag registered a clock ahead), MIN / MAX / CLS a
    -- compare (its sign registered, acted on a clock later) then a load through
    -- the adder.  hopf.py documents the ISA and emulates it exactly.  Started at a
    -- zone start when it has halted (the table bank then swaps and the field
    -- constants latch); a watchdog restarts it after 15 zones.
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
        signed(resize(s_w, 17))                  when x"C",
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
                e_ice <= registers_in(6)(0); e_rib <= registers_in(6)(1); e_ink <= registers_in(6)(2);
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
                            when "001"  => v_cond := e_ice;
                            when "010"  => v_cond := e_rib;
                            when "011"  => v_cond := e_ink;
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
                                        when "0011" => k_crg <= unsigned(e_acc(15 downto 0));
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
    -- [L] LINE ENGINE.  Kicked in the zone (row 0) and at the first source avid
    -- rise of every line (the next row).  Slots of 16 clocks, one ring a slot,
    -- one ellipse a half slot (k = 2 s + e; e = 0 the ring's first ellipse,
    -- e = 1 its second) through one datapath.  In half slot k, clock n:
    --   front, ellipse k:    0, 1 read W0, W1; 3 Y1 = yq - cy1, h1; 4 Y (- dcy), h;
    --                        5 a = h - Y, b = h + Y; 6 M1 loads (P = a b, 8 steps)
    --   SQ unit (k - 1) & 1: 6 P(k - 1) in, R(k - 3) out (one root bit a clock, 16 steps)
    --   back, ellipse k - 3: 2, 3, 4 read W0, W1, W3 / W4; 5 Y1; 6 Y; 7 M2 loads
    --                        (g R and k |Y|; the products of k - 4 out)
    --   ends, ellipse k - 5: 5 reads W2 (for k - 4); 0 cx; 1 m = cx + k Y; 2 x = sat(m -+ g R)
    -- Per ring (slot s, ring s - 3): 3, 4 the empty rule and the sort; 5 the bands;
    -- 6 / 14 the camera store reads; 8 / 16 CS loads (d' = d F >> 7), 12 / 20 done;
    -- 13 / 21 the edges; DS1 at 14, 18, 22, 26 (an edge every 4 clocks), DS2 part A
    -- at + 1 and part B at + 3 (the deposits two clocks apart); the read-modify-
    -- write units forward the deposit before.  The colour (W5) is read at 7 and
    -- held from 10.  The loop runs nr + 4 slots (85 rings: 1424 clocks; SD draws
    -- at most 44 rings: 768 clocks of its 858).
    ---------------------------------------------------------------------------
    p_line : process(clk)
        variable v_sc   : unsigned(3 downto 0);
        variable v_n    : unsigned(2 downto 0);
        variable v_e    : std_logic;
        variable v_u    : integer range 0 to 1;
        variable v_off  : signed(5 downto 0);
        variable v_d3   : std_logic_vector(2 downto 0);
        variable v_x19  : signed(18 downto 0);
        variable v_t20  : signed(19 downto 0);
        variable v_c    : std_logic;
        variable v_h1   : signed(18 downto 0);
        variable v_P1   : unsigned(31 downto 0);
        variable v_r20, v_tr20 : unsigned(19 downto 0);
        type t_v18x2 is array (0 to 1) of unsigned(17 downto 0);
        variable v_rn   : t_v18x2;
        variable v_qb   : std_logic_vector(1 downto 0);
        variable v_x20  : signed(19 downto 0);
        variable v_t21  : signed(20 downto 0);
        type t_v20x2 is array (0 to 1) of signed(19 downto 0);
        variable v_h2   : t_v20x2;
        type t_v34x2 is array (0 to 1) of signed(33 downto 0);
        variable v_P2   : t_v34x2;
        variable v_ky   : signed(21 downto 0);
        variable v_t23  : signed(22 downto 0);
        variable v_l1, v_r1, v_l2, v_r2 : signed(15 downto 0);
        variable v_c17  : signed(16 downto 0);
        variable v_t17  : signed(16 downto 0);
        variable v_cl   : signed(10 downto 0);
        variable v_pp   : unsigned(18 downto 0);
        variable v_cs   : unsigned(18 downto 0);
        variable v_ed   : signed(17 downto 0);
        variable v_e8   : signed(17 downto 0);
        variable v_on   : std_logic;
        variable v_s11  : signed(10 downto 0);
        variable v_qu, v_qv : signed(8 downto 0);
        variable v_d9   : signed(8 downto 0);
        variable v_qp, v_qm : unsigned(7 downto 0);
        variable v_ay   : signed(16 downto 0);
        variable v_dy   : signed(11 downto 0);
        variable v_s13  : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            dt_f <= dt_q;
            v_sc := e_t(3 downto 0);
            v_n  := e_t(2 downto 0);
            v_e  := e_t(3);
            if v_e = '1' then v_u := 0; else v_u := 1; end if;     -- the SQ unit swapping at n = 6: (k - 1) & 1

            -- the zone: the bank built last is read (and so cleared) once by the pixel side, then row 0 is built
            e_kick <= '0';
            if s_zone = '1' and s_zc = 16 then z_ph <= '1'; else z_ph <= '0'; end if;
            if s_zone = '1' and s_zc = 8 then
                e_lpar <= not e_lpar;
            end if;
            if s_zone = '1' and s_zc = 2560 then
                e_kick <= '1'; e_y8 <= (others => '0');
            elsif g_avr = '1' and g_arm = '1' then
                e_kick <= '1'; e_y8 <= e_y8 + resize(s_ys, 20); e_lpar <= not e_lpar;
            end if;
            e_yq <= signed(resize(e_y8(19 downto 6), 16));
            -- the slot's flags a clock after it starts (e_t (11:4) holds through the slot)
            if e_t(11 downto 4) = resize(c_nr, 8) + 3 then e_last <= '1'; else e_last <= '0'; end if;
            if e_t(11 downto 4) < resize(c_nr, 8) then e_vin <= '1'; else e_vin <= '0'; end if;

            -- the slot loop
            if e_kick = '1' then
                e_lrun <= '1'; e_t <= (others => '0'); e_jb <= (others => '0');
                vq <= (others => '0'); x_live <= "00"; bd_on <= "00";
                ed_on <= '0'; dq_on <= '0';
            elsif e_lrun = '1' then
                e_t <= e_t + 1;
                if v_sc = 15 then
                    e_jb <= e_jb + 6;
                    if e_last = '1' then e_lrun <= '0'; end if;
                end if;
            end if;

            -- table read address: word w of ring j at 6 j + w (mod 512)
            case v_sc is
                when x"9"        => v_off := to_signed(1, 6);      -- W1 of ring s (clock 1 reads W0 again)
                when x"2"        => v_off := to_signed(-12, 6);    -- W0 of ring s - 2 (back, its second ellipse)
                when x"3"        => v_off := to_signed(-11, 6);    -- W1
                when x"4"        => v_off := to_signed(-8, 6);     -- W4
                when x"5" | x"D" => v_off := to_signed(-10, 6);    -- W2 of ring s - 2 (ends)
                when x"7"        => v_off := to_signed(-13, 6);    -- W5 of ring s - 3
                when x"A"        => v_off := to_signed(-6, 6);     -- W0 of ring s - 1 (back, its first ellipse)
                when x"B"        => v_off := to_signed(-5, 6);     -- W1
                when x"C"        => v_off := to_signed(-3, 6);     -- W3
                when others      => v_off := to_signed(0, 6);      -- W0 of ring s (0, 8), idle
            end case;
            dt_ra <= e_jb + unsigned(resize(v_off, 9));

            -------------------------------------------------------------- the multiply / root units' next states
            -- M1 (Booth radix 4): the step's sum
            v_d3 := std_logic_vector(m1_lo(1 downto 0)) & m1_pm;
            case v_d3 is
                when "001" | "010" => v_x19 := resize(m1_a, 19); v_c := '0';
                when "011"         => v_x19 := shift_left(resize(m1_a, 19), 1); v_c := '0';
                when "100"         => v_x19 := not shift_left(resize(m1_a, 19), 1); v_c := '1';
                when "101" | "110" => v_x19 := not resize(m1_a, 19); v_c := '1';
                when others        => v_x19 := (others => '0'); v_c := '0';
            end case;
            v_t20 := (m1_hi & '1') + (v_x19 & v_c);
            v_h1 := v_t20(19 downto 1);
            v_P1 := unsigned(v_h1(17 downto 0)) & m1_lo(15 downto 2);   -- the product, after the 8th
            -- SQ: one root bit
            for i in 0 to 1 loop
                v_r20 := q_rem(i) & q_rad(i)(31 downto 30);
                v_tr20 := resize(q_root(i) & "01", 20);
                if v_r20 >= v_tr20 then
                    v_rn(i) := resize(v_r20 - v_tr20, 18); v_qb(i) := '1';
                else
                    v_rn(i) := v_r20(17 downto 0); v_qb(i) := '0';
                end if;
            end loop;
            -- M2 (Booth radix 4)
            for u in 0 to 1 loop
                v_d3 := std_logic_vector(m2_lo(u)(1 downto 0)) & m2_pm(u);
                case v_d3 is
                    when "001" | "010" => v_x20 := resize(m2_a(u), 20); v_c := '0';
                    when "011"         => v_x20 := shift_left(resize(m2_a(u), 20), 1); v_c := '0';
                    when "100"         => v_x20 := not shift_left(resize(m2_a(u), 20), 1); v_c := '1';
                    when "101" | "110" => v_x20 := not resize(m2_a(u), 20); v_c := '1';
                    when others        => v_x20 := (others => '0'); v_c := '0';
                end case;
                v_t21 := (m2_hi(u) & '1') + (v_x20 & v_c);
                v_h2(u) := v_t21(20 downto 1);
                v_P2(u) := v_h2(u) & signed(m2_lo(u)(15 downto 2));
            end loop;
            -- CS (radix 4, unsigned)
            case cs_lo(1 downto 0) is
                when "01"   => v_pp := resize(cs_a, 19);
                when "10"   => v_pp := shift_left(resize(cs_a, 19), 1);
                when "11"   => v_pp := resize(cs_a3, 19);
                when others => v_pp := (others => '0');
            end case;
            v_cs := cs_hi + v_pp;

            -- default steps (the loads / finals below override)
            m1_hi <= shift_right(v_h1, 2);
            m1_lo <= unsigned(v_h1(1 downto 0)) & m1_lo(15 downto 2);
            m1_pm <= m1_lo(1);
            for i in 0 to 1 loop
                q_rem(i)  <= v_rn(i);
                q_root(i) <= q_root(i)(14 downto 0) & v_qb(i);
                q_rad(i)  <= q_rad(i)(29 downto 0) & "00";
            end loop;
            for u in 0 to 1 loop
                m2_hi(u) <= shift_right(v_h2(u), 2);
                m2_lo(u) <= unsigned(v_h2(u)(1 downto 0)) & m2_lo(u)(15 downto 2);
                m2_pm(u) <= m2_lo(u)(1);
            end loop;
            cs_hi <= shift_right(v_cs, 2);
            cs_lo <= v_cs(1 downto 0) & cs_lo(7 downto 2);

            -- DS2 default: no deposit
            dy_v <= '0'; du_v <= '0';

            if e_lrun = '1' then
                case v_n is
                    ---------------------------------------------------------------------------------- n 0
                    when "000" =>
                        -- ends k - 5: cx (W2 = cx1 | cx2)
                        if v_e = '0' then b_cx <= resize(signed(dt_f(15 downto 0)), 18);
                        else b_cx <= resize(signed(dt_f(31 downto 16)), 18); end if;
                        -- CS: band (not e) loads, its weight F from the store
                        cs_lo <= unsigned(lb_q(13 downto 6)); cs_hi <= (others => '0');
                        if v_e = '1' then
                            cs_a  <= resize(bd_d0, 18);
                            cs_a3 <= resize(bd_d0, 18) + shift_left(resize(bd_d0, 18), 1);
                        else
                            cs_a  <= resize(bd_d1, 18);
                            cs_a3 <= resize(bd_d1, 18) + shift_left(resize(bd_d1, 18), 1);
                        end if;
                    ---------------------------------------------------------------------------------- n 1
                    when "001" =>
                        -- ends k - 5: m = cx + sign(Y) (k |Y| >> 10)
                        v_ky := r_ky;
                        if r_kn = '1' then v_ky := not r_ky; end if;
                        v_t23 := (resize(b_cx, 22) & '1') + (v_ky & r_kn);
                        x_m <= v_t23(22 downto 1);
                    ---------------------------------------------------------------------------------- n 2
                    when "010" =>
                        -- ends k - 5: x = sat(m -+ g R >> 9) (k - 5 = a ring's first ellipse when e = 1)
                        v_t23 := resize(x_m, 23) - signed(resize(r_s, 23));
                        v_l1 := f_sat16(v_t23);
                        v_t23 := resize(x_m, 23) + signed(resize(r_s, 23));
                        v_r1 := f_sat16(v_t23);
                        if v_e = '1' then
                            x_1l <= v_l1; x_1r <= v_r1;
                            dp_w5 <= dt_f(31 downto 8);                          -- W5 of ring s - 3
                        else
                            x_2l <= v_l1; x_2r <= v_r1;
                        end if;
                    ---------------------------------------------------------------------------------- n 3
                    when "011" =>
                        -- front k: W0
                        a_y1 <= resize(e_yq, 17) - resize(signed(dt_f(31 downto 17)), 17);
                        -- ring s - 3: the empty rule (an absent ellipse's ends = the other's right end: one band
                        -- spans the chord, the other is empty), the outer pairs
                        if v_e = '0' then
                            if prq(2)(0) = '1' then v_l1 := x_1l; v_r1 := x_1r; else v_l1 := x_2r; v_r1 := x_2r; end if;
                            if prq(2)(1) = '1' then v_l2 := x_2l; v_r2 := x_2r; else v_l2 := x_1r; v_r2 := x_1r; end if;
                            if v_l1 < v_l2 then x_e0 <= v_l1; x_hl <= v_l2; else x_e0 <= v_l2; x_hl <= v_l1; end if;
                            if v_r1 < v_r2 then x_lr <= v_r1; x_e3 <= v_r2; else x_lr <= v_r2; x_e3 <= v_r1; end if;
                            if vq(2) = '1' and (prq(2)(0) = '1' or prq(2)(1) = '1') then
                                x_live <= onq;
                            else
                                x_live <= "00";
                            end if;
                        end if;
                    ---------------------------------------------------------------------------------- n 4
                    when "100" =>
                        -- front k: Y, h (the second ellipse: Y1 - dcy, h2 from W1)
                        if v_e = '1' then v_dy := signed(dt_f(31 downto 20)); else v_dy := (others => '0'); end if;
                        a_y <= a_y1 - resize(v_dy, 17);
                        if v_e = '1' then a_h <= signed(resize(unsigned(dt_f(19 downto 6)), 16));
                        else a_h <= signed(resize(unsigned(dt_f(16 downto 3)), 16)); end if;
                        -- ring s - 3: the middle two
                        if v_e = '0' then
                            if x_hl < x_lr then x_e1 <= x_hl; x_e2 <= x_lr; else x_e1 <= x_lr; x_e2 <= x_hl; end if;
                        end if;
                        -- CS done: the band's weighted width
                        cs_p <= v_cs(18 downto 1);
                    ---------------------------------------------------------------------------------- n 5
                    when "101" =>
                        -- front k
                        a_a <= resize(a_h, 18) - resize(a_y, 18);
                        a_b <= resize(a_h, 18) + resize(a_y, 18);
                        -- back k - 3: W0 again
                        b_y1 <= resize(e_yq, 17) - resize(signed(dt_f(31 downto 17)), 17);
                        b_h1 <= unsigned(dt_f(16 downto 3));
                        b_sense <= dt_f(0);
                        -- ring s - 3: the bands
                        if v_e = '0' then
                            bd_cs0 <= resize(x_e0, 17) + resize(x_e1, 17);
                            v_t17 := resize(x_e1, 17) - resize(x_e0, 17); bd_d0 <= unsigned(v_t17(15 downto 0));
                            bd_cs1 <= resize(x_e2, 17) + resize(x_e3, 17);
                            v_t17 := resize(x_e3, 17) - resize(x_e2, 17); bd_d1 <= unsigned(v_t17(15 downto 0));
                            bd_on  <= x_live;
                        end if;
                        -- the band's edges (band 0 at e = 1; band 1 at e = 0, its centre not yet replaced)
                        if v_e = '1' then v_c17 := bd_cs0; v_on := bd_on(0); else v_c17 := bd_cs1; v_on := bd_on(1); end if;
                        v_t20 := resize(v_c17, 20) - signed(resize(cs_p, 20));
                        ed_l <= resize(shift_right(v_t20, 1), 18);
                        v_t20 := resize(v_c17, 20) + signed(resize(cs_p, 20));
                        ed_r <= resize(shift_right(v_t20, 1), 18);
                        ed_on <= v_on;
                    ---------------------------------------------------------------------------------- n 6
                    when "110" =>
                        -- front k: valid, M1 loads
                        if a_a > 0 and a_b > 0 then a_pr(to_integer(unsigned'('0' & v_e))) <= '1';
                        else a_pr(to_integer(unsigned'('0' & v_e))) <= '0'; end if;
                        m1_a <= a_a(15 downto 0); m1_lo <= unsigned(a_b(15 downto 0));
                        m1_hi <= (others => '0'); m1_pm <= '0';
                        -- SQ unit (k - 1) & 1: R(k - 3) out, P(k - 1) in
                        r_h <= q_root(v_u)(14 downto 0) & v_qb(v_u);
                        q_rad(v_u) <= v_P1; q_rem(v_u) <= (others => '0'); q_root(v_u) <= (others => '0');
                        -- back k - 3: Y (its second ellipse when e = 0), the dash position (a first ellipse)
                        if v_e = '0' then v_dy := signed(dt_f(31 downto 20)); else v_dy := (others => '0'); end if;
                        b_y <= b_y1 - resize(v_dy, 17);
                        if    b_h1(13) = '1' then b_q <= unsigned(b_y1(11 downto 4));
                        elsif b_h1(12) = '1' then b_q <= unsigned(b_y1(10 downto 3));
                        elsif b_h1(11) = '1' then b_q <= unsigned(b_y1(9 downto 2));
                        elsif b_h1(10) = '1' then b_q <= unsigned(b_y1(8 downto 1));
                        elsif b_h1(9)  = '1' then b_q <= unsigned(b_y1(7 downto 0));
                        elsif b_h1(8)  = '1' then b_q <= unsigned(b_y1(6 downto 0)) & '0';
                        elsif b_h1(7)  = '1' then b_q <= unsigned(b_y1(5 downto 0)) & "00";
                        else                      b_q <= unsigned(b_y1(4 downto 0)) & "000"; end if;
                        -- ring s - 3: band e's store cell (its centre's 8-px cell)
                        if v_e = '0' then v_c17 := bd_cs0; else v_c17 := bd_cs1; end if;
                        v_cl := v_c17(16 downto 6);
                        if v_cl < 0 then le_ra <= (others => '0');
                        elsif v_cl > signed(resize(s_ncm, 11)) then le_ra <= s_ncm;
                        else le_ra <= unsigned(v_cl(7 downto 0)); end if;
                    ---------------------------------------------------------------------------------- n 7
                    when others =>
                        -- back k - 3: M2 out (k - 4) and in (W3 / W4 = k | g; R; |Y|)
                        r_s  <= unsigned(v_P2(0)(29 downto 9));
                        r_ky <= resize(v_P2(1)(33 downto 10), 22);
                        r_kn <= m2_neg;
                        m2_a(0) <= signed(resize(unsigned(dt_f(14 downto 0)), 18));
                        m2_lo(0) <= r_h; m2_hi(0) <= (others => '0'); m2_pm(0) <= '0';
                        m2_a(1) <= resize(signed(dt_f(31 downto 15)), 18);
                        v_ay := abs(b_y);
                        m2_lo(1) <= unsigned(v_ay(15 downto 0)); m2_hi(1) <= (others => '0'); m2_pm(1) <= '0';
                        m2_neg <= b_y(16);
                        if v_e = '1' then
                            -- the dashes of ring s - 1 (band 0 runs with the phase, band 1 against it; the sense flips)
                            v_qp := b_q + s_fpa(15 downto 8);
                            v_qm := b_q - s_fpa(15 downto 8);
                            if s_flow = '0' then
                                b_on <= "11";
                            elsif b_sense = '1' then
                                if v_qm < 144 then b_on(0) <= '1'; else b_on(0) <= '0'; end if;
                                if v_qp < 144 then b_on(1) <= '1'; else b_on(1) <= '0'; end if;
                            else
                                if v_qp < 144 then b_on(0) <= '1'; else b_on(0) <= '0'; end if;
                                if v_qm < 144 then b_on(1) <= '1'; else b_on(1) <= '0'; end if;
                            end if;
                            -- the slot's flags move on
                            prq(0) <= a_pr; prq(1) <= prq(0); prq(2) <= prq(1);
                            vq(0) <= e_vin;
                            vq(1 to 2) <= vq(0 to 1);
                            onq <= b_on;
                        end if;
                end case;

                ---------------------------------------------------------------------- DS1 / DS2 (deposits)
                case v_n(1 downto 0) is
                    when "10" =>
                        -- DS2 part B's value (the rest of the edge's value; dq_* move on at this clock's end)
                        v_s13 := shift_right(dq_my, 3); v_d9 := dq_dy - v_s13(8 downto 0);
                        dy_m <= unsigned(v_d9(7 downto 0)); dy_s <= dq_sg;
                        v_s11 := shift_right(dq_mu, 2); v_qu := dq_du - v_s11(8 downto 0);
                        v_s11 := shift_right(dq_mv, 2); v_qv := dq_dv - v_s11(8 downto 0);
                        du_d <= std_logic_vector(v_qu(7 downto 0)) & std_logic_vector(v_qv(7 downto 0)); du_s <= dq_sg;
                        -- DS1: decode an edge (n 6: the band's left, + ; n 2: its right, -)
                        if v_n(2) = '1' then v_ed := ed_l; dq_sg <= '0'; else v_ed := ed_r; dq_sg <= '1'; end if;
                        v_e8 := v_ed + 2;
                        dq_c  <= resize(shift_right(v_e8, 3), 15);
                        dq_cu <= resize(shift_right(v_e8, 5), 13);
                        v_d9 := signed('0' & dp_w5(23 downto 16));
                        dq_dy <= v_d9;
                        dq_my <= f_m8(v_d9, unsigned(v_e8(2 downto 0)));
                        v_d9 := resize(signed((not dp_w5(15)) & dp_w5(14 downto 8)), 9);
                        dq_du <= v_d9;
                        dq_mu <= f_m4(v_d9, unsigned(v_e8(4 downto 3)));
                        v_d9 := resize(signed((not dp_w5(7)) & dp_w5(6 downto 0)), 9);
                        dq_dv <= v_d9;
                        dq_mv <= f_m4(v_d9, unsigned(v_e8(4 downto 3)));
                        dq_on <= ed_on;
                    when "11" =>
                        -- DS2 part A: the edge's first cells (all of it into cell 0 when left of the line); the
                        -- values follow a clock after the cells (the read-modify-write adds them two after that)
                        if dq_on = '1' then
                            if dq_c < 0 then
                                dy_v <= '1'; dy_a <= (others => '0');
                            elsif dq_c < 1024 then
                                dy_v <= '1'; dy_a <= unsigned(dq_c(9 downto 0));
                            end if;
                            if dq_cu < 0 then
                                du_v <= '1'; du_a <= (others => '0');
                            elsif dq_cu < 256 then
                                du_v <= '1'; du_a <= unsigned(dq_cu(7 downto 0));
                            end if;
                        end if;
                    when "00" =>
                        -- part A's values
                        if dq_c < 0 then dy_m <= unsigned(dq_dy(7 downto 0)); else dy_m <= unsigned(dq_my(10 downto 3)); end if;
                        if dq_cu < 0 then
                            du_d <= std_logic_vector(dq_du(7 downto 0)) & std_logic_vector(dq_dv(7 downto 0));
                        else
                            du_d <= std_logic_vector(dq_mu(9 downto 2)) & std_logic_vector(dq_mv(9 downto 2));
                        end if;
                        dy_s <= dq_sg; du_s <= dq_sg;
                    when others =>
                        -- DS2 part B: the second cells (their values at the next DS1 clock)
                        if dq_on = '1' and dq_c >= 0 and dq_c < 1023 then
                            dy_v <= '1'; dy_a <= unsigned(dq_c(9 downto 0)) + 1;
                        end if;
                        if dq_on = '1' and dq_cu >= 0 and dq_cu < 255 then
                            du_v <= '1'; du_a <= unsigned(dq_cu(7 downto 0)) + 1;
                        end if;
                end case;
            end if;
        end if;
    end process p_line;

    ---------------------------------------------------------------------------
    -- Read-modify-write units: the deposit's cell read (its address on the
    -- line engine's bank this clock), the word into the fabric, the add (from
    -- the deposit two clocks before when it is the same cell: its write lands
    -- a clock after this read), the write.
    ---------------------------------------------------------------------------
    p_rmw : process(clk)
        variable v_b  : unsigned(11 downto 0);
        variable v_m  : unsigned(11 downto 0);
        variable v_t  : unsigned(12 downto 0);
        variable v_bu : std_logic_vector(15 downto 0);
        variable v_u, v_v : unsigned(7 downto 0);
        variable v_t9 : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            -- luma
            -- (the deposit's value, dy_m / dy_s, is set a clock after its cell and held through this add)
            uy_v1 <= dy_v; uy_a1 <= dy_a;
            uy_v2 <= uy_v1; uy_a2 <= uy_a1;
            uy_v3 <= uy_v2; uy_a3 <= uy_a2;
            if uy_a1 = uy_a3 and uy_v3 = '1' then uy_mf <= '1'; else uy_mf <= '0'; end if;
            if e_lpar = '0' then uy_qf <= unsigned(cy0_q); else uy_qf <= unsigned(cy1_q); end if;
            if uy_mf = '1' then v_b := uy_wd2; else v_b := uy_qf; end if;
            v_m := resize(dy_m, 12);
            if dy_s = '1' then v_m := not v_m; end if;
            v_t := (v_b & '1') + (v_m & dy_s);
            uy_wd <= v_t(12 downto 1); uy_wd2 <= uy_wd;
            uy_wa <= uy_a2; uy_we <= uy_v2;
            -- chroma (8-bit U, V)
            uu_v1 <= du_v; uu_a1 <= du_a;
            uu_v2 <= uu_v1; uu_a2 <= uu_a1;
            uu_v3 <= uu_v2; uu_a3 <= uu_a2;
            if uu_a1 = uu_a3 and uu_v3 = '1' then uu_mf <= '1'; else uu_mf <= '0'; end if;
            if e_lpar = '0' then uu_qf <= cu0_q; else uu_qf <= cu1_q; end if;
            if uu_mf = '1' then v_bu := uu_wd2; else v_bu := uu_qf; end if;
            v_u := unsigned(du_d(15 downto 8)); v_v := unsigned(du_d(7 downto 0));
            if du_s = '1' then v_u := not v_u; v_v := not v_v; end if;
            v_t9 := (unsigned(v_bu(15 downto 8)) & '1') + (v_u & du_s);
            uu_wd(15 downto 8) <= std_logic_vector(v_t9(8 downto 1));
            v_t9 := (unsigned(v_bu(7 downto 0)) & '1') + (v_v & du_s);
            uu_wd(7 downto 0) <= std_logic_vector(v_t9(8 downto 1));
            uu_wd2 <= uu_wd;
            uu_wa <= uu_a2; uu_we <= uu_v2;
        end if;
    end process p_rmw;

    -- cell buffer ports: the line engine's bank (e_lpar) gets the read-modify-write, the other the pixel side's
    -- read and clear
    cy0_ra <= dy_a when e_lpar = '0' else p_rc;
    cy1_ra <= dy_a when e_lpar = '1' else p_rc;
    cy0_wa <= uy_wa when e_lpar = '0' else p_cwa;
    cy1_wa <= uy_wa when e_lpar = '1' else p_cwa;
    cy0_wd <= std_logic_vector(uy_wd) when e_lpar = '0' else (others => '0');
    cy1_wd <= std_logic_vector(uy_wd) when e_lpar = '1' else (others => '0');
    cy0_we <= uy_we when e_lpar = '0' else p_cwe;
    cy1_we <= uy_we when e_lpar = '1' else p_cwe;
    cu0_ra <= du_a when e_lpar = '0' else p_rc(9 downto 2);
    cu1_ra <= du_a when e_lpar = '1' else p_rc(9 downto 2);
    cu0_wa <= uu_wa when e_lpar = '0' else p_uwa;
    cu1_wa <= uu_wa when e_lpar = '1' else p_uwa;
    cu0_wd <= uu_wd when e_lpar = '0' else (others => '0');
    cu1_wd <= uu_wd when e_lpar = '1' else (others => '0');
    cu0_we <= uu_we when e_lpar = '0' else p_uwe;
    cu1_we <= uu_we when e_lpar = '1' else p_uwe;

    ---------------------------------------------------------------------------
    -- [S] Camera: luma (or the Osc: two drifting triangle lattices) -> the
    -- 8-pixel cell's mean -> x8 = the field's auto-range (CLO, CRG from the
    -- engine) -> T = 1.8 x^1.3 (two lines: max(x - x/4 - x/16, x - 36), Q7) ->
    -- F = 1 + K6 (T - 1) (Q7) -> the vertical slew in the store (loaded
    -- directly on the field's first row).  Two serial radix-4 units, a cell
    -- every 8 clocks; the store read at CE + 18 and the write at CE + 21 land
    -- on slot clocks 1 and 4 (the line engine reads on 7 and 0).
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l   : unsigned(7 downto 0);
        variable v_pp1, v_s1 : unsigned(18 downto 0);
        variable v_s7  : unsigned(6 downto 0);
        variable v_pp3, v_s3 : unsigned(9 downto 0);
        variable v_x8  : unsigned(7 downto 0);
        variable v_f   : unsigned(15 downto 0);
        variable v_d, v_n : signed(15 downto 0);
    begin
        if rising_edge(clk) then
            -- Osc
            if s_zone = '1' then
                s_ox <= shift_left(resize(s_ota(15 downto 8), 16), 7);
                s_oy <= shift_left(resize(s_ota(15 downto 8), 16), 6);
            elsif data_in.avid = '1' then
                s_ox <= s_ox + resize(s_xs & "0000000", 16);
            elsif s_avq = '1' then
                s_ox <= shift_left(resize(s_ota(15 downto 8), 16), 7);
                s_oy <= s_oy + shift_left(resize(s_oys, 16), 2);
            end if;

            -- 1: sample (luma above black, 0 .. 239) and its column
            if s_osc = '1' then
                s_lin <= resize(f_tri7(s_ox(15 downto 8)), 8) + resize(f_tri7(s_oy(15 downto 8)), 8);
            else
                v_l := unsigned(data_in.y(9 downto 2));
                if v_l > 16 then s_lin <= v_l - 16; else s_lin <= (others => '0'); end if;
            end if;
            s_lav <= data_in.avid;
            if data_in.avid = '1' then s_col <= s_col + 1; else s_col <= (others => '0'); end if;
            s_lc <= s_col;
            -- 2: the 8-px cell's sum (restarted on each cell's first pixel)
            s_lav2 <= s_lav; s_lc2 <= s_lc;
            if s_lc(2 downto 0) = "000" then
                s_bx <= resize(s_lin, 11);
            else
                s_bx <= s_bx + resize(s_lin, 11);
            end if;
            -- 3: the cell end (CE = the clock after): the cell's mean
            s_ce(1 to 20) <= s_ce(0 to 19);
            if s_lav2 = '1' and s_lc2(2 downto 0) = "111" then
                s_ce(0) <= '1'; s_hc <= s_bx(10 downto 3);
            else
                s_ce(0) <= '0';
            end if;
            -- CE: the field's range; v = 4 hc - CLO
            if s_zgo = '1' then
                s_cmin <= (others => '1'); s_cmax <= (others => '0');
            elsif s_ce(0) = '1' then
                if s_hc < s_cmin then s_cmin <= s_hc; end if;
                if s_hc > s_cmax then s_cmax <= s_hc; end if;
            end if;
            if s_ce(0) = '1' then
                c_v <= signed(resize(shift_left(resize(s_hc, 10), 2), 11)) - signed(resize(k_clo, 11));
            end if;
            -- unit 1 (CE + 1 .. 6): x8 = min(v CRG >> 10, 255), 0 for v <= 0
            case c1_lo(1 downto 0) is
                when "01"   => v_pp1 := resize(k_crg, 19);
                when "10"   => v_pp1 := shift_left(resize(k_crg, 19), 1);
                when "11"   => v_pp1 := resize(c_crg3, 19);
                when others => v_pp1 := (others => '0');
            end case;
            v_s1 := c1_hi + v_pp1;
            if s_ce(1) = '1' then
                c1_hi <= (others => '0'); c1_lo <= unsigned(c_v(9 downto 0)); c1_neg <= c_v(10);
            else
                c1_hi <= shift_right(v_s1, 2);
                c1_lo <= v_s1(1 downto 0) & c1_lo(9 downto 2);
            end if;
            if s_ce(7) = '1' then
                if c1_neg = '1' then v_x8 := (others => '0');
                elsif c1_hi > 255 then v_x8 := (others => '1');
                else v_x8 := c1_hi(7 downto 0); end if;
                if c_ink = '1' then v_x8 := not v_x8; end if;                     -- Ink: dark engraves
                c2_x <= v_x8;
            end if;
            -- CE + 8: T = 1.8 x^1.3 (Q7, x = x8 / 256) as the upper of two lines (within 5 % of full scale)
            if s_ce(8) = '1' then
                -- (= x - min(x / 4 + x / 16, 36))
                v_s7 := resize(c2_x(7 downto 2), 7) + resize(c2_x(7 downto 4), 7);
                if v_s7 > 36 then v_s7 := to_unsigned(36, 7); end if;
                c2_t <= c2_x - resize(v_s7, 8);
            end if;
            -- unit 3 (CE + 13 .. 17): CK T (radix 4 on T)
            case c3_lo(1 downto 0) is
                when "01"   => v_pp3 := resize(k_ck, 10);
                when "10"   => v_pp3 := shift_left(resize(k_ck, 10), 1);
                when "11"   => v_pp3 := resize(c_ck3, 10);
                when others => v_pp3 := (others => '0');
            end case;
            v_s3 := c3_hi + v_pp3;
            if s_ce(13) = '1' then
                c3_lo <= c2_t; c3_hi <= (others => '0');
            else
                c3_hi <= shift_right(v_s3, 2);
                c3_lo <= v_s3(1 downto 0) & c3_lo(7 downto 2);
            end if;
            -- CE + 18: F = min((CK T + 8192 - 128 CK) >> 6, 255); the store read of the cell
            if s_ce(18) = '1' then
                v_f := (c3_hi(7 downto 0) & c3_lo) + resize(c_fk, 16);
                if v_f(15 downto 14) /= "00" then s_ft <= (others => '1'); else s_ft <= v_f(13 downto 6); end if;
            end if;
            -- the cells' store reads in order (the counter restarts on each line)
            s_crd <= s_ce(17);
            if s_lav = '1' and s_lav2 = '0' then
                s_cri <= (others => '0');
            elsif s_ce(17) = '1' then
                s_cra <= s_cri; s_cri <= s_cri + 1;
            end if;
            if s_ce(19) = '1' then s_cold <= unsigned(lb_q(13 downto 0)); end if;
            -- CE + 20: the vertical slew (1/8 a row, 1/2 at SD; the field's first row loads); written at CE + 21
            s_lb_we <= '0';
            if s_ce(20) = '1' then
                v_d := signed(shift_left(resize(s_ft, 16), 6)) - signed(resize(s_cold, 16));
                if s_sd = '1' then v_d := shift_right(v_d, 1); else v_d := shift_right(v_d, 3); end if;
                v_n := signed(resize(s_cold, 16)) + v_d;
                if s_cfirst = '1' then v_n := signed(shift_left(resize(s_ft, 16), 6)); end if;
                s_lb_we <= '1'; s_lb_wa <= s_cra;
                s_lb_wd <= "00" & std_logic_vector(v_n(13 downto 0));
            end if;
            if s_zgo = '1' then
                s_cfirst <= '1'; s_cseen <= '0';
            elsif s_lav = '1' and s_lav2 = '0' then
                if s_cseen = '1' then s_cfirst <= '0'; end if;
                s_cseen <= '1';
            end if;
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- [P] PIXEL PATH.  Cell c of the drawn bank is read at T0 - 2 + 2c (one a
    -- pixel pair, cleared once read) into the prefix S (12-bit modular, from the
    -- line start); the 8-px chroma cell k at T0 + 8k + 2.  Per pixel: L = (3 S[c]
    -- + S[c -+ 1]) / 4, E = exp(-1.2 L / 128) (table, interpolated; 8 bits on),
    -- g = min(1 - E, 2E) 7 / 64 (5 bits); per 8-px cell the hue q = 512 |S_U| /
    -- (the cell's four luma sums) (6 bits), a serial divider each for U and V
    -- (valid from stage 16 for its 8 pixels); then the chroma 2 q g (max 448) and
    -- the compose (U / V swapped there: the hardware shows U as Cr).
    ---------------------------------------------------------------------------
    p_cap  <= p_run and p_ph;
    p_ucap <= p_cap when p_rc(1 downto 0) = "10" else '0';

    p_pix : process(clk)
        variable v_l   : unsigned(13 downto 0);
        variable v_df  : unsigned(7 downto 0);
        variable v_ne, v_g8 : unsigned(7 downto 0);
        variable v_2e  : unsigned(8 downto 0);
        variable v_mn  : unsigned(11 downto 0);
        variable v_xU, v_xV : unsigned(12 downto 0);
        variable v_tU, v_tV : unsigned(13 downto 0);
        variable v_bU, v_bV : std_logic;
    begin
        if rising_edge(clk) then
            -- the read pointer (address held two clocks a cell)
            if g_pre = '1' or z_ph = '1' then
                p_run <= '1'; p_ph <= '1'; p_rc <= (others => '0');
            else
                p_ph <= not p_ph;
                if p_run = '1' and p_ph = '1' then
                    if p_rc = s_whalf then
                        p_run <= '0'; p_rc <= (others => '0');
                    else
                        p_rc <= p_rc + 1;
                    end if;
                end if;
            end if;
            p_upd <= p_cap;
            if p_cap = '1' then
                if e_lpar = '0' then p_yq <= unsigned(cy1_q); else p_yq <= unsigned(cy0_q); end if;
            end if;
            p_cwe <= p_cap; p_cwa <= p_rc;
            p_uupd <= p_ucap;
            if p_ucap = '1' then
                if e_lpar = '0' then p_uq <= cu1_q; else p_uq <= cu0_q; end if;
                p_uwa0 <= p_rc(9 downto 2);
            end if;
            p_uw1 <= p_uupd; p_uwe <= p_uw1;
            p_uwa1 <= p_uwa0; p_uwa <= p_uwa1;

            -- the prefix sums (S: S[c + 1], S[c], S[c - 1] around the pixel pair at stage 3)
            if g_start = '1' then
                p_s <= (others => '0');
                p_su <= (others => '0'); p_sv <= (others => '0');
                p_bc <= (others => '0');
            else
                p_bc <= p_bc + 1;
                if p_upd = '1' then
                    p_s2 <= p_s1; p_s1 <= p_s; p_s <= p_s + p_yq;
                end if;
                if p_uupd = '1' then
                    p_su <= p_su + unsigned(p_uq(15 downto 8)); p_sv <= p_sv + unsigned(p_uq(7 downto 0));
                end if;
            end if;

            -- 3 -> 4: L, its table address and quarter (even pixel: S[c - 1], odd: S[c + 1])
            if p_bc(0) = '1' then
                v_l := shift_left(resize(p_s1, 14), 1) + resize(p_s1, 14) + resize(p_s2, 14);
            else
                v_l := shift_left(resize(p_s1, 14), 1) + resize(p_s1, 14) + resize(p_s, 14);
            end if;
            if v_l(13 downto 12) /= "00" then
                p_ta <= (others => '1'); p_f4 <= "11";
            else
                p_ta <= v_l(11 downto 4); p_f4 <= v_l(3 downto 2);
            end if;
            -- 4 -> 5 the table (EBR); 5 -> 6 fabric; 6 -> 7: E = E0 - dE f / 4
            p_f5 <= p_f4; p_f6 <= p_f5;
            p_e0 <= unsigned(t_q(9 downto 0)); p_de <= unsigned(t_q(15 downto 10));
            v_df := (others => '0');
            if p_f6(0) = '1' then v_df := resize(p_de, 8); end if;
            if p_f6(1) = '1' then v_df := v_df + shift_left(resize(p_de, 8), 1); end if;
            p_e <= p_e0 - resize(v_df(7 downto 2), 10);
            p_ed(8) <= p_e(9 downto 2);
            for k in 9 to 19 loop p_ed(k) <= p_ed(k - 1); end loop;

            -- the 8-px cell's luma (the sum of its four cell sums, each max 1023): +1, +3, +5, +7 of the cell
            if p_s(11 downto 10) /= "00" then v_mn := to_unsigned(1023, 12); else v_mn := p_s; end if;
            case p_bc is
                when "001"         => p_s8 <= v_mn;
                when "011" | "101" => p_s8 <= p_s8 + v_mn;
                when others        => null;
            end case;
            -- the chroma sums' magnitudes and signs (+5)
            if p_su(7) = '1' then p_au <= (not p_su) + 1; else p_au <= p_su; end if;
            if p_sv(7) = '1' then p_av <= (not p_sv) + 1; else p_av <= p_sv; end if;
            p_sgu <= p_su(7); p_sgv <= p_sv(7);
            if p_su = 0 then p_zu <= '1'; else p_zu <= '0'; end if;
            if p_sv = 0 then p_zv <= '1'; else p_zv <= '0'; end if;
            -- the dividers: q = 64 x 8 |S| / S8 (6 bits; 63 when 8 |S| >= S8, 0 when S = 0): load at +7, the
            -- saturation test r >= D at +8, quotient bits at +9 .. +14 (r = 2 r - D while it fits)
            if p_bc = "000" then v_xU := '0' & dv_rU; v_xV := '0' & dv_rV;
            else v_xU := dv_rU & '0'; v_xV := dv_rV & '0'; end if;
            v_tU := resize(v_xU, 14) - resize(dv_d, 14);
            v_tV := resize(v_xV, 14) - resize(dv_d, 14);
            v_bU := not v_tU(13); v_bV := not v_tV(13);
            case p_bc is
                when "111" =>
                    if dv_zU = '1' then p_rU <= (others => '0');
                    elsif dv_tU = '1' then p_rU <= (others => '1');
                    else p_rU <= dv_qU; end if;
                    if dv_zV = '1' then p_rV <= (others => '0');
                    elsif dv_tV = '1' then p_rV <= (others => '1');
                    else p_rV <= dv_qV; end if;
                    p_rsU <= dv_sU; p_rsV <= dv_sV;
                    dv_rU <= shift_left(resize(p_au, 12), 3); dv_rV <= shift_left(resize(p_av, 12), 3);
                    dv_d  <= p_s8 + v_mn;
                    dv_sU <= p_sgu; dv_sV <= p_sgv; dv_zU <= p_zu; dv_zV <= p_zv;
                when "000" =>
                    dv_tU <= v_bU; dv_tV <= v_bV;
                when others =>
                    if v_bU = '1' then dv_rU <= v_tU(11 downto 0); else dv_rU <= v_xU(11 downto 0); end if;
                    if v_bV = '1' then dv_rV <= v_tV(11 downto 0); else dv_rV <= v_xV(11 downto 0); end if;
                    dv_qU <= dv_qU(4 downto 0) & v_bU;
                    dv_qV <= dv_qV(4 downto 0) & v_bV;
            end case;

            -- 15 -> 16: g = min(1 - E, 2E) x 7 / 64 (0 .. 18; the 7 / 8 squares the hue's 8 |S|)
            v_ne := not p_ed(15);
            v_2e := p_ed(15) & '0';
            if resize(v_ne, 9) < v_2e then v_g8 := v_ne; else v_g8 := v_2e(7 downto 0); end if;
            v_g8 := v_g8 - shift_right(v_g8, 3);
            p_g <= v_g8(7 downto 3);
            -- 16 -> 17: the cell's hue; g, 3 g
            p_q17U <= p_rU; p_n17U <= p_rsU; p_q17V <= p_rV; p_n17V <= p_rsV;
            p_g17 <= p_g;
            p_g3  <= resize(p_g, 7) + shift_left(resize(p_g, 7), 1);
            -- 17 -> 18: radix-4 partials of q g
            p_a18U <= resize(f_pp(p_q17U(1 downto 0), p_g17, p_g3), 9)
                      + shift_left(resize(f_pp(p_q17U(3 downto 2), p_g17, p_g3), 9), 2);
            p_b18U <= f_pp(p_q17U(5 downto 4), p_g17, p_g3);
            p_a18V <= resize(f_pp(p_q17V(1 downto 0), p_g17, p_g3), 9)
                      + shift_left(resize(f_pp(p_q17V(3 downto 2), p_g17, p_g3), 9), 2);
            p_b18V <= f_pp(p_q17V(5 downto 4), p_g17, p_g3);
            p_n18U <= p_n17U; p_n18V <= p_n17V;
            -- 18 -> 19: q g
            p_m19U <= resize(p_a18U, 11) + shift_left(resize(p_b18U, 11), 4);
            p_m19V <= resize(p_a18V, 11) + shift_left(resize(p_b18V, 11), 4);
            p_n19U <= p_n18U; p_n19V <= p_n18V;
            -- 18 -> 19: the luma's value (Light: 1 - E; Ink: E)
            if p_lt = '1' then p_v19 <= (not p_ed(18)) & "11"; else p_v19 <= p_ed(18) & "00"; end if;
            -- 19 -> 20: the chroma 2 q g (max 448); the luma and the paper / navy tints
            if p_m19U > 224 then p_cu20 <= to_unsigned(448, 9); else p_cu20 <= p_m19U(7 downto 0) & '0'; end if;
            if p_m19V > 224 then p_cv20 <= to_unsigned(448, 9); else p_cv20 <= p_m19V(7 downto 0) & '0'; end if;
            p_n20U <= p_n19U; p_n20V <= p_n19V;
            p_ya20 <= p_v19 - shift_right(p_v19, 3);
            if p_lt = '1' then
                p_yb20 <= to_unsigned(64, 7) - resize(shift_right(p_v19, 5), 7) + resize(shift_right(p_ed(19), 5), 7);
                p_ub20 <= to_unsigned(512, 10) + resize(shift_right(p_ed(19), 5), 10);
                p_vb20 <= to_unsigned(512, 10) - resize(shift_right(p_ed(19), 7), 10);
            else
                p_yb20 <= to_unsigned(64, 7) - resize(shift_right(p_v19, 5), 7);
                p_ub20 <= to_unsigned(512, 10) - resize(shift_right(p_ed(19), 3), 10);
                p_vb20 <= to_unsigned(512, 10) + resize(shift_right(p_ed(19), 4), 10);
            end if;
            -- 20 -> 21: compose (BT.601: U = Cb), out swapped (the hardware shows U as Cr)
            p_y21 <= p_ya20 + resize(p_yb20, 10);
            if p_n20V = '1' then p_u21 <= p_vb20 - resize(p_cv20, 10); else p_u21 <= p_vb20 + resize(p_cv20, 10); end if;
            if p_n20U = '1' then p_v21 <= p_ub20 - resize(p_cu20, 10); else p_v21 <= p_ub20 + resize(p_cu20, 10); end if;
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- [F] Output conditioning: chroma [1 2 2 2 2 2 2 2 1]/16 (two adjacent
    -- 8-sums of 7-bit samples, resynced once 8 blank samples are in: 7 x
    -- neutral + the newest), luma [1 2 1]/4 at the same centre, luma 13/16, the
    -- blanking gate.  The syncs leave with the filters' centre (s_*21 holds the
    -- pixel of av(C_AV)).
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_s : unsigned(11 downto 0);
        variable v_s11 : unsigned(10 downto 0);
        variable v_dl : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            if av(21) = '0' then
                s_y16 <= to_unsigned(64, 10); s_u16 <= to_unsigned(512, 10); s_v16 <= to_unsigned(512, 10);
            else
                s_y16 <= p_y21; s_u16 <= p_u21; s_v16 <= p_v21;
            end if;
            s_bah <= s_bah(6 downto 0) & av(21);
            s_cr(0) <= std_logic_vector(s_u16(9 downto 3)) & std_logic_vector(s_v16(9 downto 3));
            for k in 1 to 7 loop s_cr(k) <= s_cr(k - 1); end loop;
            yd(1) <= s_y16;
            for k in 2 to 5 loop yd(k) <= yd(k - 1); end loop;
            if s_bah = "00000000" then
                s_bau <= to_unsigned(448, 10) + s_u16(9 downto 3);
                s_bav <= to_unsigned(448, 10) + s_v16(9 downto 3);
            else
                s_bau <= s_bau + s_u16(9 downto 3) - unsigned(s_cr(7)(13 downto 7));
                s_bav <= s_bav + s_v16(9 downto 3) - unsigned(s_cr(7)(6 downto 0));
            end if;
            s_baud <= s_bau; s_bavd <= s_bav;
            v_s := resize(yd(5), 12) + shift_left(resize(yd(4), 12), 1) + resize(yd(3), 12);
            s_y17 <= v_s(11 downto 2);
            v_s11 := resize(s_bau, 11) + s_baud; s_u18 <= v_s11(10 downto 1);
            v_s11 := resize(s_bav, 11) + s_bavd; s_v18 <= v_s11(10 downto 1);
            if s_y17 > 64 then v_dl := s_y17 - 64; else v_dl := (others => '0'); end if;
            s_y18 <= s_y17 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
            if av(C_AV - 2) = '1' then
                s_y20 <= s_y18; s_u20 <= s_u18; s_v20 <= s_v18;
            else
                s_y20 <= to_unsigned(64, 10); s_u20 <= to_unsigned(512, 10); s_v20 <= to_unsigned(512, 10);
            end if;
            s_y21 <= s_y20; s_u21 <= s_u20; s_v21 <= s_v20;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s_y21);
    data_out.u       <= std_logic_vector(s_u21);
    data_out.v       <= std_logic_vector(s_v21);
    data_out.hsync_n <= s_hsync_sr(C_LAT - 1);
    data_out.vsync_n <= s_vsync_sr(C_LAT - 1);
    data_out.field_n <= s_field_sr(C_LAT - 1);
    data_out.avid    <= av(C_AV);

end architecture hopf;
