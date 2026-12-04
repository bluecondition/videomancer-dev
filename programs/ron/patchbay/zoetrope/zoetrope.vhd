-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Zoetrope v0.1.0 -- Patchbay: a phenakistoscope disc frozen by a strobe, the camera's last sixteen strobes round it.
--
-- The patch:
--   polar module   : virtual-1080 coordinates about the disc centre -> one vectoring CORDIC at 1/16 of the pixel
--                    rate (encoder.vhd's unit) -> angle, and log2 r through a serial normaliser + a 64-entry
--                    correction ROM -> V = (log2 Rf - log2 r) x N ln2 / 2 pi (one serial multiplier); angle and V
--                    interpolated linearly to the pixel rate.  S10 Polar Out feeds the same registers from two
--                    ramps (rows of square frames).
--   sample & hold  : U = N (angle - disc phase) -> frame f, u; V -> ring k, v: square cells (log radius); the disc
--                    phase is held between strobes (K3 = the strobe's field divider, K4 = the slip per flash)
--   pose           : (-cycles x f) mod N -> one of 8 poses; a figure per ring (k mod 8): run tables in block RAM
--                    (16 rows, 3 runs a row, the run ends interpolated between rows), coverage from the distance
--                    in pixels (log-domain AA scale from the interpolators' steps)
--   time ring      : the camera's centre square box-averaged into 32 x 32 cells (column sums in one RAM), cut to
--                    four tones, one picture per strobe into a ring of 16 (four parity banks: bilinear reads);
--                    dark rings (S9 Film: every ring, on a ground of the picture's darkest tone) show them in round
--                    windows held upright (per-sector cos / sin table, four small multiplies), slot = strobe count -
--                    age of the sector; S11 Osc: a Lissajous knot at each strobe's phase, dark on light
--   shutter (P12)  : each run and window streaks backward along the rotation through a comb on the radius; above
--                    half the comb's teeth also cut grooves into every ring (the reach grows to the top)
--   gearing (S7)   : Vernier turns alternate rings a quarter frame round either way, creeping apart a 1/N frame a
--                    strobe
--   compose        : keylines, window rim, picture, figure layers, streak -> colour ids (block RAM) -> K5 hue
--                    sets, S8 paper -> the palette -> output conditioning (chroma [1 2 2 2 2 2 2 2 1]/16, luma
--                    [1 2 1], luma 13/16, blanking gate)
--
--   K1 Frames, K2 Size, K3 Strobe, K4 Speed, K5 Ink, K6 Camera, P12 SHUTTER
--   S7 Gearing Equal / Vernier, S8 Paper Cream / Night, S9 Rings Toys / Film, S10 Polar In / Out,
--   S11 Source Video / Osc
-- Shell (heirloom/lozenge via tenbit/encoder): generated avid, one latency, output conditioning, virtual 1080.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.zoetrope_pkg.all;
use work.all;

architecture zoetrope of program_top is
    constant C_CO  : integer := 73;   -- the colour output (s_y79 .. : stage C_CO)
    constant C_LAT : integer := C_CO + 3;   -- = processing_delay_clks (the output register is stage C_LAT + 1)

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

    -- 8-bit angle -> sign | 3-bit magnitude of round(7 sin)
    function f_sin3sm(a : unsigned(7 downto 0)) return std_logic_vector is
        variable i : unsigned(5 downto 0);
    begin
        if a(6) = '0' then i := a(5 downto 0); else i := not a(5 downto 0); end if;
        return a(7) & std_logic_vector(C_ZT_SIN3(to_integer(i)));
    end function;

    -- x (7-bit signed) x m (0 .. 7) as one add of gated operands
    function f_mul3(x : signed(6 downto 0); m : unsigned(2 downto 0)) return signed is
        variable a, b, c : signed(9 downto 0);
    begin
        a := (others => '0'); b := (others => '0'); c := (others => '0');
        if m(0) = '1' then a := resize(x, 10); end if;
        if m(1) = '1' then b := shift_left(resize(x, 10), 1); end if;
        if m(2) = '1' then c := shift_left(resize(x, 10), 2); end if;
        return a + b + c;
    end function;

    -- the AA unit from 2 ^ (e / 1024): ((4 + m) << ip) >> 2
    function f_aexp(e : unsigned(4 downto 0)) return unsigned is
        variable m : unsigned(9 downto 0);
    begin
        m := shift_left(resize("1" & e(1 downto 0), 10), to_integer(e(4 downto 2)));
        return m(9 downto 2);
    end function;

    -- picture tone n -> colour key (12 / 8 / 9 / 10: the four tones of the ring's picture inks)
    function f_tkey(n : unsigned(1 downto 0)) return unsigned is
    begin
        case n is
            when "00"   => return to_unsigned(12, 4);
            when "01"   => return to_unsigned(8, 4);
            when "10"   => return to_unsigned(9, 4);
            when others => return to_unsigned(10, 4);
        end case;
    end function;

    -- compose candidate c of zone z -> colour key: c 0 keyline, 1 window rim, 3 .. 5 layers 2 .. 0 (keys 15 .. 13:
    -- the colour-id ROM resolves the figure's ink; rim: 3 the slot; hub: 3 .. 5 the discs), 6 streak, 15 none
    function f_ckey(z : std_logic_vector(3 downto 0); ue : std_logic;
                    sk : unsigned(3 downto 0); c : unsigned(3 downto 0); film : std_logic) return unsigned is
    begin
        if c = 15 then
            if z(0) = '1' and film = '1' then return to_unsigned(12, 4); end if;     -- S9 Film: the darkest picture tone
            return to_unsigned(0, 4);
        end if;
        if c = 0 then
            if ue = '1' then return to_unsigned(12, 4); else return to_unsigned(11, 4); end if;
        end if;
        if z(0) = '1' then
            case to_integer(c) is
                when 1      => return to_unsigned(10, 4);
                when 3      => return to_unsigned(15, 4);
                when 4      => return to_unsigned(14, 4);
                when 5      => return to_unsigned(13, 4);
                when 6      => return sk;
                when others => return to_unsigned(0, 4);
            end case;
        elsif z(2) = '1' then
            if c = 3 then return to_unsigned(1, 4); end if;
        elsif z(1) = '1' then
            case to_integer(c) is
                when 3      => return to_unsigned(3, 4);
                when 4      => return to_unsigned(2, 4);
                when 5      => return to_unsigned(1, 4);
                when others => return to_unsigned(0, 4);
            end case;
        end if;
        return to_unsigned(0, 4);
    end function;

    ---------------------------------------------------------------------------
    -- memories
    ---------------------------------------------------------------------------
    attribute no_rw_check : boolean;
    -- the time ring: four parity banks (x parity, y parity) of 16 slots x 16 x 16 tones
    type t_ring is array (0 to 4095) of std_logic_vector(1 downto 0);
    signal rg0, rg1, rg2, rg3 : t_ring := (others => "00");
    attribute no_rw_check of rg0 : signal is true;
    attribute no_rw_check of rg1 : signal is true;
    attribute no_rw_check of rg2 : signal is true;
    attribute no_rw_check of rg3 : signal is true;
    signal rg_wa : unsigned(11 downto 0) := (others => '0');
    signal rg_wd : std_logic_vector(1 downto 0) := "00";
    signal rg_we : std_logic_vector(3 downto 0) := "0000";
    signal rg_a0, rg_a1, rg_a2, rg_a3 : unsigned(11 downto 0) := (others => '0');
    signal rg_q0, rg_q1, rg_q2, rg_q3 : std_logic_vector(1 downto 0) := "00";
    -- capture column sums
    type t_col is array (0 to 31) of std_logic_vector(15 downto 0);
    signal col : t_col := (others => x"0000");
    attribute no_rw_check of col : signal is true;
    signal col_ra, col_wa : unsigned(4 downto 0) := (others => '0');
    signal col_q, col_wd : std_logic_vector(15 downto 0) := x"0000";
    signal col_we : std_logic := '0';
    -- the field engine: register file (sector table at 224 .. 255, read by the pixel path while idle), program
    signal rf : t_c_zt_rf := C_ZT_RF;
    attribute no_rw_check of rf : signal is true;
    signal rf_ra, rf_wa : unsigned(7 downto 0) := (others => '0');
    signal rf_q, rf_wd : std_logic_vector(15 downto 0) := (others => '0');
    signal rf_we : std_logic := '0';
    signal uc_a  : unsigned(7 downto 0) := (others => '0');
    signal uc_q  : std_logic_vector(15 downto 0) := (others => '0');
    -- figure ROMs, colour id ROMs
    signal fe_a, fo_a : unsigned(8 downto 0) := (others => '0');
    signal fe_q, fo_q : std_logic_vector(39 downto 0) := (others => '0');
    signal id_af : unsigned(8 downto 0) := (others => '0');
    signal id_qf : std_logic_vector(7 downto 0) := (others => '0');
    -- sync ring
    type t_yr is array (0 to 255) of std_logic_vector(3 downto 0);
    signal yr : t_yr := (others => "1110");
    attribute no_rw_check of yr : signal is true;
    signal y_wp, y_rp : unsigned(7 downto 0) := (others => '0');
    signal y_q  : std_logic_vector(3 downto 0) := "1110";
    type t_sy is array (C_CO - 2 to C_LAT) of std_logic_vector(2 downto 0);
    signal s_sy : t_sy := (others => "111");
    -- output chroma ring
    type t_dl is array (0 to 15) of std_logic_vector(15 downto 0);
    signal da : t_dl := (others => (others => '0'));
    attribute no_rw_check of da : signal is true;
    signal s_dp : unsigned(3 downto 0) := to_unsigned(0, 4);
    signal s_dr : unsigned(3 downto 0) := to_unsigned(10, 4);
    signal s_qa, s_fa : std_logic_vector(15 downto 0) := (others => '0');

    -- generated avid: s_gav_sr(k) = avid of the stage-(k+2) pixel (taps 0, 1 and C_CO - 3 .. in fabric)
    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_gav_sr : t_bit_shift := (others => '0');
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_wm1 : unsigned(11 downto 0) := to_unsigned(1919, 12);
    signal g_start : std_logic := '0';

    -- timing, zone, width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(12 downto 0) := (others => '0');
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);
    signal m_xc   : unsigned(1 downto 0) := "00";
    signal m_vs   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal m_xs   : unsigned(5 downto 0) := to_unsigned(16, 6);
    signal m_x0   : signed(16 downto 0) := to_signed(-15208, 17);   -- (the left pixels X + 9 px: the beam leads the pixel path by 9)
    signal m_th1, m_th2, m_th3 : unsigned(16 downto 0) := (others => '0');

    -- per-field values (hardwired: switches, stepped knobs, per-N tables, the strobe; the rest from the engine)
    signal c_n    : unsigned(2 downto 0) := to_unsigned(4, 3);
    signal c_ks   : unsigned(2 downto 0) := (others => '0');
    signal c_mm   : unsigned(3 downto 0) := to_unsigned(6, 4);
    signal c_vern, c_night, c_film, c_out, c_osc : std_logic := '0';
    signal c_nn   : unsigned(4 downto 0) := to_unsigned(16, 5);
    signal c_na   : unsigned(1 downto 0) := "10";             -- N = 2^(a + 2) + (b /= 0: 2^b)
    signal c_nb   : unsigned(1 downto 0) := "00";
    signal c_fc   : unsigned(3 downto 0) := (others => '0');
    signal c_s    : unsigned(3 downto 0) := (others => '0');
    signal q_strobe : std_logic := '0';
    signal c_live : std_logic_vector(15 downto 0) := (others => '0');
    signal z_live : std_logic := '0';
    signal c_cap, z_cap : std_logic := '0';
    signal c_cslot, z_cslot : unsigned(3 downto 0) := (others => '0');
    -- engine ports
    signal c_T    : unsigned(15 downto 0) := (others => '0');
    signal c_lrf  : unsigned(15 downto 0) := to_unsigned(18832, 16);
    signal c_dz   : unsigned(15 downto 0) := (others => '0');
    signal c_z0   : unsigned(15 downto 0) := (others => '0');
    signal c_dvl  : unsigned(12 downto 0) := (others => '0');
    signal c_sh   : unsigned(9 downto 0) := (others => '0');
    signal c_hw0  : unsigned(9 downto 0) := to_unsigned(133, 10);
    signal c_s461 : signed(11 downto 0) := to_signed(461, 12);   -- 461 - shutter (the rim slot's leading end)
    signal c_rc   : unsigned(9 downto 0) := (others => '0');
    signal c_fref : unsigned(4 downto 0) := (others => '0');
    signal c_vo, c_nvo : unsigned(15 downto 0) := (others => '0');   -- the Vernier offset (half a frame + the creep; turns, Q.16) and its negative
    signal c_osp  : unsigned(15 downto 0) := (others => '0');
    signal c_ca   : unsigned(15 downto 0) := to_unsigned(17478, 16);
    signal c_aout : unsigned(7 downto 0) := to_unsigned(12, 8);
    signal c_kn   : unsigned(13 downto 0) := to_unsigned(7230, 14);
    signal c_b    : unsigned(9 downto 0) := to_unsigned(348, 10);
    signal c_t1, c_t2, c_t3 : unsigned(9 downto 0) := (others => '1');   -- the hub discs (V above the hub edge >> 4)
    signal c_slo, c_shi : unsigned(9 downto 0) := (others => '0');    -- the rim slot's v range
    signal c_ts   : unsigned(1 downto 0) := (others => '0');
    signal c_kmx  : unsigned(3 downto 0) := to_unsigned(6, 4);
    signal c_hide : std_logic := '1';

    -- the field engine (zoetrope.py: 16-bit ALU, serial multiplier / shifter, 9 clocks an instruction)
    type t_est is (E_IDLE, E_F1, E_F2, E_F3, E_R1, E_R2, E_R3, E_R4, E_X1, E_X2, E_X3, E_EX, E_MUL, E_PS,
                   E_W1, E_W2, E_WB);
    signal e_st   : t_est := E_IDLE;
    attribute fsm_encoding : string;
    attribute fsm_encoding of e_st : signal is "none";
    signal e_pc   : unsigned(7 downto 0) := (others => '0');
    signal e_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal e_a, e_b, e_in : unsigned(15 downto 0) := (others => '0');
    signal e_p    : unsigned(31 downto 0) := (others => '0');
    signal e_cnt  : unsigned(4 downto 0) := (others => '0');
    signal e_ptr  : unsigned(4 downto 0) := (others => '0');
    signal e_wc   : std_logic_vector(3 downto 0) := (others => '0');
    signal e_ld_ex, e_ld_ps, e_ld_w2 : std_logic := '0';     -- the result register's loads (= in E_EX / E_PS / E_W2)

    -- beam
    signal b_x   : signed(16 downto 0) := (others => '0');
    signal l_y   : signed(23 downto 0) := (others => '0');
    signal l_ov  : signed(19 downto 0) := (others => '0');
    signal l_first : std_logic := '1';

    -- CORDIC, log, interpolators
    signal q16   : unsigned(3 downto 0) := (others => '0');
    signal cq_shx, cq_shy : unsigned(2 downto 0) := (others => '0');
    signal cq_ai : unsigned(3 downto 0) := (others => '0');
    signal cq_ld, cq_x, cq_r, cq_y : std_logic := '0';
    signal cu_x, cu_y : signed(17 downto 0) := (others => '0');
    signal cu_z  : unsigned(15 downto 0) := (others => '0');
    signal pg_x  : signed(17 downto 0) := (others => '0');
    signal lg_v  : unsigned(16 downto 0) := (others => '0');
    signal lg_c  : unsigned(4 downto 0) := (others => '0');
    signal lg_m  : unsigned(9 downto 0) := (others => '0');
    signal lg_cr : unsigned(6 downto 0) := (others => '0');
    signal lg_e  : unsigned(4 downto 0) := (others => '0');
    signal lg_l  : unsigned(15 downto 0) := (others => '0');
    signal lm_mc : signed(18 downto 0) := (others => '0');
    signal lm_mp : unsigned(13 downto 0) := (others => '0');
    signal lm_acc : signed(19 downto 0) := (others => '0');
    signal iv_new, iv_prev : signed(16 downto 0) := (others => '0');
    signal iv_d  : signed(16 downto 0) := (others => '0');
    signal iv_acc : signed(20 downto 0) := (others => '0');
    -- theta - T per sample, interpolated (Q.4) with the natural 16-bit wrap: the short way round the branch cut
    signal ux, u_prev : unsigned(15 downto 0) := (others => '0');
    signal ua_d  : signed(15 downto 0) := (others => '0');
    signal ua_acc : unsigned(19 downto 0) := (others => '0');
    -- AA unit A = g / 128 (Q.10 cell units per 1/8 pixel) and its stage-aligned copies
    signal ag_e  : signed(16 downto 0) := (others => '0');
    signal ag_a  : unsigned(7 downto 0) := (others => '0');
    signal ag_h60 : unsigned(9 downto 0) := (others => '0');    -- 4A (half a pixel: the run dilation)
    signal ag_r61 : unsigned(11 downto 0) := (others => '0');   -- 12 + 13A (the window rim)
    signal ag_k64 : unsigned(11 downto 0) := (others => '0');   -- 12 + 8A (keylines)

    -- pixel path (pN_ = the value for the pixel at stage N)
    signal p52_t  : unsigned(15 downto 0) := (others => '0');
    signal p52_v  : signed(16 downto 0) := (others => '0');
    signal p52_tab, p52_neg, p52_hub : std_logic := '0';
    signal p53_f  : unsigned(4 downto 0) := (others => '0');
    signal p53_ufr, p53_vl : unsigned(9 downto 0) := (others => '0');
    signal p53_k  : unsigned(3 downto 0) := (others => '0');
    signal p53_zt, p53_zr, p53_zh, p53_zg : std_logic := '0';
    -- carried: zone (3 table, 2 rim, 1 hub, 0 ring), ring k, u, v
    type t_z4 is array (54 to 69) of std_logic_vector(3 downto 0);
    signal pz : t_z4 := (others => "0000");
    type t_k4 is array (54 to 69) of unsigned(3 downto 0);
    signal pk : t_k4 := (others => (others => '0'));
    type t_u10 is array (54 to 64) of unsigned(9 downto 0);
    signal pu, pv : t_u10 := (others => (others => '0'));
    signal p54_a1 : signed(5 downto 0) := (others => '0');
    signal p55_a  : unsigned(4 downto 0) := (others => '0');
    signal p55_vf : unsigned(13 downto 0) := (others => '0');
    type t_j4 is array (56 to 60) of unsigned(3 downto 0);
    signal pj, pt, pslot : t_j4 := (others => (others => '0'));
    signal p56_wt : std_logic_vector(15 downto 0) := (others => '0');
    signal p57_ps : unsigned(2 downto 0) := (others => '0');
    type t_l1 is array (57 to 66) of std_logic;
    signal plive : t_l1 := (others => '0');
    signal p57_m1, p57_m2, p57_m3, p57_m4 : signed(9 downto 0) := (others => '0');
    type t_sc is array (57 to 60) of std_logic;
    signal psc : t_sc := (others => '0');                       -- the rotation's common sign (cos < 0)
    signal p58_px, p58_py : signed(11 downto 0) := (others => '0');
    signal p59_ax, p59_ay : unsigned(10 downto 0) := (others => '0');
    signal p59_dx, p59_dy : signed(10 downto 0) := (others => '0');
    signal p60_mx, p60_mn : unsigned(10 downto 0) := (others => '0');
    signal p60_tx, p60_ty : unsigned(8 downto 0) := (others => '0');
    type t_slot7 is array (0 to 2) of signed(6 downto 0);
    type t_slot6 is array (0 to 2) of unsigned(5 downto 0);
    type t_slot2 is array (0 to 2) of unsigned(1 downto 0);
    type t_slot12 is array (0 to 2) of signed(11 downto 0);
    type t_slot8 is array (0 to 2) of unsigned(7 downto 0);
    signal p60_s0, p60_e0, p60_s1, p60_e1 : t_slot6 := (others => (others => '0'));
    signal p60_pa, p60_pb : unsigned(5 downto 0) := (others => '0');
    signal p61_l, p62_l : t_slot2 := (others => "00");
    signal p61_S, p61_E : t_slot8 := (others => (others => '0'));   -- run ends, Q.8 of the cell
    signal p61_sv : std_logic_vector(2 downto 0) := "000";
    signal p61_d  : signed(11 downto 0) := (others => '0');
    signal p60_cc : unsigned(9 downto 0) := (others => '0');
    signal c_gw   : unsigned(8 downto 0) := (others => '0');   -- P12 grooves: the comb's reach (SH - 512) / 2 above half
    signal p61_gr, p62_gr : std_logic := '0';
    signal p61_uph, p61_umh : signed(11 downto 0) := (others => '0');
    signal p61_w  : signed(12 downto 0) := (others => '0');
    signal p61_hw : unsigned(8 downto 0) := (others => '0');
    type t_w3 is array (61 to 64) of unsigned(2 downto 0);
    signal pwx, pwy : t_w3 := (others => (others => '0'));
    type t_p1 is array (61 to 63) of std_logic;
    signal pxp, pyp : t_p1 := (others => '0');
    signal p62_a  : t_slot12 := (others => (others => '0'));
    signal p62_lit, p62_vs : std_logic_vector(2 downto 0) := "000";
    signal p62_in, p62_wr, p62_wv : std_logic := '0';
    signal p62_wm, p62_wd : signed(12 downto 0) := (others => '0');
    signal p63_r00, p63_r01, p63_r10, p63_r11 : unsigned(1 downto 0) := "00";
    signal p63_st, p63_sw : std_logic := '0';
    signal p63_sl : unsigned(1 downto 0) := (others => '0');
    type t_i63 is array (63 to 65) of std_logic;
    signal pin, pwr : t_i63 := (others => '0');
    type t_l3 is array (63 to 65) of std_logic_vector(2 downto 0);
    signal pll : t_l3 := (others => "000");
    signal p64_top, p64_bot : unsigned(4 downto 0) := (others => '0');
    signal p64_st : std_logic := '0';
    signal p64_sk : unsigned(3 downto 0) := (others => '0');
    signal p64_vh : unsigned(9 downto 0) := (others => '0');
    signal p64_dr : signed(11 downto 0) := (others => '0');
    signal p64_ue, p64_k1, p64_k2, p64_sl : std_logic := '0';
    signal p65_val : unsigned(7 downto 0) := (others => '0');
    signal p65_h1, p65_h2, p65_h3, p65_sl, p65_kl, p65_ue, p65_st : std_logic := '0';
    signal p65_sk : unsigned(3 downto 0) := (others => '0');
    signal p66_on : std_logic_vector(6 downto 0) := (others => '0');
    signal p66_tk, p66_sk : unsigned(3 downto 0) := (others => '0');
    signal p66_ue : std_logic := '0';
    signal p67_fk : unsigned(3 downto 0) := (others => '0');
    signal pal_a : unsigned(8 downto 0) := (others => '0');
    signal pal_q, p72_w : std_logic_vector(15 downto 0) := (others => '0');
    signal s_y79, s_u79, s_v79 : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- capture
    signal k_avq  : std_logic := '0';
    signal k_ny   : signed(24 downto 0) := (others => '0');   -- the coming line's Y (Q.12) + 512 (from the beam's l_y)
    signal k_cy, k_cyl : unsigned(5 downto 0) := (others => '1');
    signal k_rowst : std_logic := '0';
    signal k_cx, k_cxd : unsigned(5 downto 0) := (others => '1');
    signal k_hacc : unsigned(10 downto 0) := (others => '0');
    signal k_y6   : unsigned(5 downto 0) := (others => '0');
    signal k_cm   : std_logic := '0';
    signal k_cmx  : unsigned(4 downto 0) := (others => '0');
    signal k_cmh  : unsigned(10 downto 0) := (others => '0');
    signal k_cm1, k_cm2, k_cm3 : std_logic := '0';
    signal k_oh   : std_logic := '0';                         -- the Osc's hit test (serial over the four crossings)
    signal k_yin, k_yin2 : unsigned(9 downto 0) := (others => '0');
    signal k_cxa  : unsigned(5 downto 0) := (others => '1');
    signal k_old  : unsigned(15 downto 0) := (others => '0');
    signal k_em   : std_logic := '0';
    signal k_any  : std_logic := '0';
    type t_x5 is array (0 to 3) of unsigned(4 downto 0);
    signal k_xi, k_xr, k_xq : t_x5 := (others => (others => '0'));   -- Osc crossings (cell columns)
    signal k_hs, k_hsq : std_logic := '1';
    signal k_os   : unsigned(2 downto 0) := (others => '0');
    signal k_yq   : unsigned(9 downto 0) := (others => '0');

    -- output conditioning
    signal s_bau, s_bav, s_baud, s_bavd : unsigned(12 downto 0) := to_unsigned(4096, 13);
    signal s_bah : std_logic_vector(7 downto 0) := (others => '0');
    signal s_u81, s_v81, s_u82, s_v82 : unsigned(9 downto 0) := to_unsigned(512, 10);
    type t_yd is array (1 to 6) of unsigned(9 downto 0);
    signal s_yd : t_yd := (others => to_unsigned(64, 10));
    signal s_y81, s_y82 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_yo : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_uo, s_vo : unsigned(9 downto 0) := to_unsigned(512, 10);

begin

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    p_yr : process(clk)
    begin
        if rising_edge(clk) then
            y_q <= yr(to_integer(y_rp));
            yr(to_integer(y_wp)) <= data_in.field_n & data_in.vsync_n & data_in.hsync_n & g_avid;
            y_wp <= y_wp + 1;
            y_rp <= y_wp - (C_CO - 5);              -- s_gav_sr(C_CO - 3) = avid of the stage C_CO - 1 pixel; s_sy(k) = stage k + 1
            s_sy(C_CO - 2) <= y_q(3 downto 1);
            for k in C_CO - 1 to C_LAT loop s_sy(k) <= s_sy(k - 1); end loop;
        end if;
    end process p_yr;

    p_rg0 : process(clk)
    begin
        if rising_edge(clk) then
            rg_q0 <= rg0(to_integer(rg_a0));
            if rg_we(0) = '1' then rg0(to_integer(rg_wa)) <= rg_wd; end if;
        end if;
    end process p_rg0;
    p_rg1 : process(clk)
    begin
        if rising_edge(clk) then
            rg_q1 <= rg1(to_integer(rg_a1));
            if rg_we(1) = '1' then rg1(to_integer(rg_wa)) <= rg_wd; end if;
        end if;
    end process p_rg1;
    p_rg2 : process(clk)
    begin
        if rising_edge(clk) then
            rg_q2 <= rg2(to_integer(rg_a2));
            if rg_we(2) = '1' then rg2(to_integer(rg_wa)) <= rg_wd; end if;
        end if;
    end process p_rg2;
    p_rg3 : process(clk)
    begin
        if rising_edge(clk) then
            rg_q3 <= rg3(to_integer(rg_a3));
            if rg_we(3) = '1' then rg3(to_integer(rg_wa)) <= rg_wd; end if;
        end if;
    end process p_rg3;

    p_col : process(clk)
    begin
        if rising_edge(clk) then
            col_q <= col(to_integer(col_ra));
            if col_we = '1' then col(to_integer(col_wa)) <= col_wd; end if;
        end if;
    end process p_col;

    p_rf : process(clk)
    begin
        if rising_edge(clk) then
            rf_q <= rf(to_integer(rf_ra));
            if rf_we = '1' then rf(to_integer(rf_wa)) <= rf_wd; end if;
        end if;
    end process p_rf;

    p_uc : process(clk)
    begin
        if rising_edge(clk) then
            uc_q <= C_ZT_UC(to_integer(uc_a));
        end if;
    end process p_uc;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            fe_q  <= C_ZT_FE(to_integer(fe_a));
            fo_q  <= C_ZT_FO(to_integer(fo_a));
            id_qf <= C_ZT_ID(to_integer(id_af));
            pal_q <= C_ZT_PAL2(to_integer(pal_a));
        end if;
    end process p_rom;

    ---------------------------------------------------------------------------
    -- Controls, vblank zone
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            case to_integer(unsigned(s_tid)) is
                when 0 | 4 | 8 | 12 => m_xc <= "10"; m_xs <= to_unsigned(32, 6); m_x0 <= to_signed(-11216, 17);
                when 5 | 6 | 14     => m_xc <= "01"; m_xs <= to_unsigned(24, 6); m_x0 <= to_signed(-15132, 17);
                when others         => m_xc <= "00"; m_xs <= to_unsigned(16, 6); m_x0 <= to_signed(-15208, 17);
            end case;
            m_vs  <= f_vstep_y(s_tid);
            m_th1 <= C_ZT_TH1(to_integer(unsigned(s_tid)));
            m_th2 <= C_ZT_TH2(to_integer(unsigned(s_tid)));
            m_th3 <= C_ZT_TH3(to_integer(unsigned(s_tid)));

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
            elsif s_zc /= 8191 then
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
            end if;
            g_wm1 <= s_w - 1;

            s_gav_sr(0) <= g_avid; s_gav_sr(1) <= s_gav_sr(0);
            s_gav_sr(C_CO - 3) <= y_q(0);
            for i in C_CO - 2 to C_LAT - 1 loop s_gav_sr(i) <= s_gav_sr(i - 1); end loop;
        end if;
    end process p_ctrl;

    ---------------------------------------------------------------------------
    -- Field sequencer, hardwired part (zone clocks 20 .. 31): switches, K1 / K5 zones, K3 strobe divider, the
    -- per-N tables, the strobe (count, slot, capture), the live flags; the engine starts at zone clock 40
    ---------------------------------------------------------------------------
    p_seq : process(clk)
        type t_mm is array (0 to 15) of integer range 2 to 15;
        constant C_MMT : t_mm := (15, 14, 13, 12, 12, 11, 10, 9, 8, 7, 6, 5, 5, 4, 3, 2);
        variable v_k  : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            if s_zone = '1' and s_zc = 20 then
                c_vern <= registers_in(6)(0); c_night <= registers_in(6)(1); c_film <= registers_in(6)(2);
                c_out <= registers_in(6)(3); c_osc <= registers_in(6)(4);
                -- K1 Frames / K5 Ink: eight zones, a new zone latches 8 counts inside it, both ends always
                v_k := unsigned(registers_in(0));
                if v_k(9 downto 3) = "0000000" then c_n <= "000";
                elsif v_k(9 downto 3) = "1111111" then c_n <= "111";
                elsif v_k(6 downto 3) /= "0000" and v_k(6 downto 3) /= "1111" then c_n <= v_k(9 downto 7); end if;
                v_k := unsigned(registers_in(4));
                if v_k(9 downto 3) = "0000000" then c_ks <= "000";
                elsif v_k(9 downto 3) = "1111111" then c_ks <= "111";
                elsif v_k(6 downto 3) /= "0000" and v_k(6 downto 3) /= "1111" then c_ks <= v_k(9 downto 7); end if;
                -- K3 Strobe: every M fields, M = 15 .. 2
                c_mm <= to_unsigned(C_MMT(to_integer(unsigned(registers_in(2)(9 downto 6)))), 4);
                -- live: the picture captured in the last field
                if z_cap = '1' then
                    c_live(to_integer(z_cslot)) <= z_live;
                end if;
            end if;
            if s_zone = '1' and s_zc = 30 then
                c_nn <= C_ZT_N(to_integer(c_n));
                -- N = 2^(a + 2) + 2^b (b = 0: none): 6 8 10 12 16 18 20 24
                case to_integer(c_n) is
                    when 0      => c_na <= "00"; c_nb <= "01";
                    when 1      => c_na <= "01"; c_nb <= "00";
                    when 2      => c_na <= "01"; c_nb <= "01";
                    when 3      => c_na <= "01"; c_nb <= "10";
                    when 4      => c_na <= "10"; c_nb <= "00";
                    when 5      => c_na <= "10"; c_nb <= "01";
                    when 6      => c_na <= "10"; c_nb <= "10";
                    when others => c_na <= "10"; c_nb <= "11";
                end case;
                -- the strobe
                if c_fc + 1 >= c_mm then
                    q_strobe <= '1'; z_cap <= '1'; c_fc <= (others => '0'); c_s <= c_s + 1;
                else
                    q_strobe <= '0'; z_cap <= '0'; c_fc <= c_fc + 1;
                end if;
            end if;
            if s_zone = '1' and s_zc = 31 then
                z_cslot <= c_s + 1;
                z_live <= '0';
            end if;
            -- the capture's live flag (any tone above zero this field)
            if k_em = '1' and rg_wd /= "00" and c_cap = '1' then z_live <= '1'; end if;
            -- quasi-static decodes of the engine's ports
            if c_rc >= 336 then c_hide <= '1'; else c_hide <= '0'; end if;
            if c_sh < 186 then c_ts <= "00"; elsif c_sh < 467 then c_ts <= "01"; else c_ts <= "10"; end if;
            if c_sh > 512 then c_gw <= resize(shift_right(c_sh - 512, 1), 9); else c_gw <= (others => '0'); end if;
        end if;
    end process p_seq;

    ---------------------------------------------------------------------------
    -- Field engine (zone clock 40 on): the knob glides, the disc phase (slip, strobe step, creep), the breath,
    -- log2 Rf, the hub ring, the Polar Out steps (exp2), the shutter, the iris, the AA constants, the reference
    -- sector and the sector table (zoetrope.py PROGRAM).  9 clocks an instruction; ~3,200 clocks a field.
    ---------------------------------------------------------------------------
    p_eng : process(clk)
        variable v_op : integer range 0 to 15;
        variable v_b6 : unsigned(5 downto 0);
        variable v_x  : signed(17 downto 0);
        variable v_bb : unsigned(15 downto 0);
        variable v_sub : std_logic;
        variable v_k  : unsigned(3 downto 0);
        variable v_s  : unsigned(16 downto 0);
        variable v_c  : boolean;
        variable v_a8 : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            rf_we <= '0';
            uc_a <= e_pc;
            v_op := to_integer(unsigned(e_ir(15 downto 12)));
            v_b6 := unsigned(e_ir(5 downto 0));
            case to_integer(v_b6(2 downto 0)) is
                when 0      => e_in <= resize(unsigned(registers_in(1)), 16);
                when 1      => e_in <= resize(unsigned(registers_in(3)), 16);
                when 2      => e_in <= resize(unsigned(registers_in(5)), 16);
                when 3      => e_in <= resize(unsigned(registers_in(7)), 16);
                when 4      => e_in <= (0 => q_strobe, others => '0');
                when 5      => e_in <= (0 => c_out, others => '0');
                when 6      => e_in <= resize(c_nn, 16);
                when others => e_in <= resize(m_vs, 16);
            end case;
            -- the read port: the engine's address, or (idle) the sector table for the stage-54 pixel
            if e_st = E_IDLE then rf_ra <= "111" & p53_f; end if;
            -- the sine of the sector angle (sign | magnitude), shared by WT's two halves
            if e_st = E_W1 then v_a8 := e_a(15 downto 8) + 64; else v_a8 := e_a(15 downto 8); end if;
            -- the one-hot multiplier operand: EXP 2 ^ e(13:10), SHL 2 ^ k
            if e_st = E_X3 then v_k := e_a(13 downto 10); else v_k := v_b6(3 downto 0); end if;
            -- the one adder: A + B, A - B (carry in = 1)
            if v_op = 2 then v_sub := '1'; else v_sub := '0'; end if;
            v_bb := e_b xor (15 downto 0 => v_sub);
            v_x := (resize(signed(e_a), 17) & '1') + (resize(signed(v_bb), 17) & v_sub);
            -- the result register: every E_EX (ops that write nothing never reach E_WB; products overwrite it in
            -- E_PS, each step, the last being the product), E_W2; the loads are flags registered a state early
            if e_ld_ex = '1' then rf_wd <= std_logic_vector(v_x(16 downto 1));
            elsif e_ld_ps = '1' then rf_wd <= std_logic_vector(e_p(15 downto 0));
            elsif e_ld_w2 = '1' then rf_wd <= e_wc & f_sin3sm(v_a8) & std_logic_vector(e_b(15 downto 12)) & "0000";
            end if;
            e_ld_ex <= '0'; e_ld_ps <= '0'; e_ld_w2 <= '0';
            if not (s_zone = '1' and s_zc = 40) then
                if e_st = E_R4 and v_op /= 0 then e_ld_ex <= '1'; end if;
                if (e_st = E_EX and (v_op = 6 or v_op = 8)) or (e_st = E_MUL and e_cnt = 1) or (e_st = E_PS and e_cnt /= 0) then
                    e_ld_ps <= '1';
                end if;
                if e_st = E_W1 then e_ld_w2 <= '1'; end if;
            end if;
            if s_zone = '1' and s_zc = 40 then
                e_st <= E_F1; e_pc <= (others => '0'); e_ptr <= (others => '0');
            else
                case e_st is
                    when E_IDLE => null;
                    when E_F1 => e_st <= E_F2;                                   -- uc_a <= pc
                    when E_F2 => e_st <= E_F3;                                   -- the ROM reads
                    when E_F3 => e_ir <= uc_q; e_st <= E_R1;
                    when E_R1 =>
                        rf_ra <= "00" & unsigned(e_ir(11 downto 6)); e_st <= E_R2;
                        if v_op = 14 then                                       -- JMP (255: halt)
                            if e_ir(7 downto 0) = x"FF" then
                                e_st <= E_IDLE; c_cap <= z_cap; c_cslot <= z_cslot;
                            else
                                e_pc <= unsigned(e_ir(7 downto 0)); e_st <= E_F1;
                            end if;
                        end if;
                    when E_R2 =>
                        if v_op = 12 then                                       -- LDX: table t, by N or mode
                            if v_b6(5 downto 4) = "11" then
                                rf_ra <= "01" & v_b6(5 downto 3) & v_b6(2) & m_xc;
                            else
                                rf_ra <= "01" & v_b6(5 downto 3) & c_n;
                            end if;
                        else
                            rf_ra <= "00" & v_b6;
                        end if;
                        e_st <= E_R3;
                    when E_R3 =>
                        if v_op = 3 or v_op = 11 or v_op = 12 then e_a <= (others => '0');   -- MOV / IN / LDX: 0 + b
                        else e_a <= unsigned(rf_q); end if;
                        e_st <= E_R4;
                    when E_R4 =>
                        if v_op = 11 then e_b <= e_in;                           -- IN
                        elsif v_op = 4 then e_b <= unsigned(resize(signed(v_b6), 16));   -- ADI
                        elsif v_op = 5 then                                      -- SHL: x 2^k
                            e_b <= (others => '0'); e_b(to_integer(v_k)) <= '1';
                        else e_b <= unsigned(rf_q); end if;
                        if v_op = 0 then e_st <= E_X1; else e_st <= E_EX; end if;
                    when E_X1 => rf_ra <= "10" & e_a(9 downto 4); e_st <= E_X2;   -- EXP: the mantissa
                    when E_X2 => e_st <= E_X3;
                    when E_X3 =>
                        e_a <= unsigned(rf_q);
                        e_b <= (others => '0'); e_b(to_integer(v_k)) <= '1';
                        e_p <= (others => '0'); e_cnt <= to_unsigned(16, 5); e_st <= E_MUL;
                    when E_EX =>
                        e_st <= E_WB;
                        case v_op is
                            when 5 | 7 | 9 => e_p <= (others => '0'); e_cnt <= to_unsigned(16, 5); e_st <= E_MUL;
                            when 6      => e_p <= x"0000" & e_a; e_cnt <= v_b6(4 downto 0); e_st <= E_PS;
                            when 8      => e_cnt <= v_b6(4 downto 0); e_st <= E_PS;
                            when 13     =>                                       -- SKP
                                case v_b6(1 downto 0) is
                                    when "00"   => v_c := e_a = 0;
                                    when "01"   => v_c := e_a(15) = '1';
                                    when "10"   => v_c := e_a(15) = '0';
                                    when others => v_c := e_a /= 0;
                                end case;
                                if v_c then e_pc <= e_pc + 2; else e_pc <= e_pc + 1; end if;
                                e_st <= E_F1;
                            when 15     => e_st <= E_W1;                         -- WT
                            when others => null;                                 -- ADD SUB ADI MOV IN LDX
                        end case;
                    when E_MUL =>
                        -- right-shift form: P(31:16) + (b0 ? A : 0), then >> 1
                        if e_b(0) = '1' then v_s := resize(e_p(31 downto 16), 17) + resize(e_a, 17);
                        else v_s := resize(e_p(31 downto 16), 17); end if;
                        e_p <= v_s & e_p(15 downto 1);
                        e_b <= '0' & e_b(15 downto 1);
                        e_cnt <= e_cnt - 1;
                        if e_cnt = 1 then                                        -- MUL: then 16 more (P hi)
                            e_st <= E_PS;
                            if v_op = 7 then e_cnt <= to_unsigned(16, 5); else e_cnt <= (others => '0'); end if;
                        end if;
                    when E_PS =>
                        if e_cnt = 0 then
                            e_st <= E_WB;
                        else
                            e_p <= '0' & e_p(31 downto 1); e_cnt <= e_cnt - 1;
                        end if;
                    when E_W1 =>
                        e_wc <= f_sin3sm(v_a8); e_st <= E_W2;
                    when E_W2 =>
                        rf_wa <= "111" & e_ptr; rf_we <= '1';
                        e_ptr <= e_ptr + 1; e_pc <= e_pc + 1; e_st <= E_F1;
                    when E_WB =>
                        rf_wa <= "00" & unsigned(e_ir(11 downto 6)); rf_we <= '1';
                        e_pc <= e_pc + 1; e_st <= E_F1;
                end case;
            end if;
        end if;
    end process p_eng;

    -- the engine's ports (register-file words 48 .. 62)
    p_port : process(clk)
    begin
        if rising_edge(clk) then
            if rf_we = '1' and rf_wa(7 downto 6) = "00" then
                case to_integer(rf_wa(5 downto 0)) is
                    when 40     => c_kn <= unsigned(rf_wd(13 downto 0));
                    when 41     => c_t1 <= unsigned(rf_wd(9 downto 0));
                    when 42     => c_t2 <= unsigned(rf_wd(9 downto 0));
                    when 43     => c_t3 <= unsigned(rf_wd(9 downto 0));
                    when 44     => c_b <= unsigned(rf_wd(9 downto 0));
                    when 45     => c_slo <= unsigned(rf_wd(9 downto 0));
                    when 46     => c_shi <= unsigned(rf_wd(9 downto 0));
                    when 48     => c_T <= unsigned(rf_wd);
                    when 49     => c_lrf <= unsigned(rf_wd);
                    when 50     => c_kmx <= unsigned(rf_wd(13 downto 10));
                    when 51     => c_dz <= unsigned(rf_wd);
                    when 52     => c_z0 <= unsigned(rf_wd);
                    when 53     => c_dvl <= unsigned(rf_wd(12 downto 0));
                    when 54     => c_sh <= unsigned(rf_wd(9 downto 0));
                    when 55     => c_hw0 <= unsigned(rf_wd(9 downto 0));
                    when 56     => c_s461 <= signed(rf_wd(11 downto 0));
                    when 57     => c_rc <= unsigned(rf_wd(9 downto 0));
                    when 58     => c_fref <= unsigned(rf_wd(4 downto 0));
                    when 59     => c_vo <= unsigned(rf_wd);
                    when 60     => c_osp <= unsigned(rf_wd);
                    when 61     => c_ca <= unsigned(rf_wd);
                    when 62     => c_aout <= unsigned(rf_wd(7 downto 0));
                    when 63     => c_nvo <= unsigned(rf_wd);
                    when others => null;
                end case;
            end if;
        end if;
    end process p_port;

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
                if g_cnt = g_wm1 or g_hsr = '1' then
                    g_avid <= '0';
                end if;
            end if;
        end if;
    end process p_gavid;
    g_start <= '1' when (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') else '0';

    ---------------------------------------------------------------------------
    -- Beam: X (virtual, Q.4) of the stage-3 pixel, running on through the blank; Y (Q.12) per line; the strip's
    -- V (Q.16) per line
    ---------------------------------------------------------------------------
    p_beam : process(clk)
    begin
        if rising_edge(clk) then
            if s_gav_sr(0) = '1' and s_gav_sr(1) = '0' then
                b_x <= m_x0;
            else
                b_x <= b_x + signed(resize(m_xs, 17));
            end if;
            -- (the strip's V: l_ov counts from the first line; the table edge -B is subtracted at the sample)
            if s_zone = '1' and s_zc = 200 then
                l_y  <= to_signed(-540 * 4096, 24) - signed(resize(m_vs & "000", 24));
                l_ov <= (others => '0'); l_first <= '1';
            elsif g_start = '1' then
                l_y  <= l_y + signed(resize(m_vs & "0000", 24));
                if l_first = '0' then l_ov <= l_ov + signed(resize(c_dvl, 20)); end if;
                l_first <= '0';
            end if;
        end if;
    end process p_beam;

    ---------------------------------------------------------------------------
    -- Polar: encoder.vhd's CORDIC (vectoring, at 1/16 of the pixel rate; q16 = 0 loads the stage-3 pixel's
    -- sample, 1 .. 8 full iterations, 9 rescales, 10 .. 15 y only).  The radius (after 8 iterations) goes through
    -- a serial normaliser (q16 10 .. 2), the correction ROM (3, 4) and the serial multiplier x KN (5 .. 13):
    -- V = (log2 Rf - log2 r) N ln2 / 2 pi.  Both interpolators reload at q16 = 15 with the sample two periods
    -- back and its successor: the output is the stage-51 pixel's.
    ---------------------------------------------------------------------------
    p_cordic : process(clk)
        type t_atn is array (0 to 15) of integer;
        constant C_ATN : t_atn := (8192, 4836, 2555, 1297, 651, 326, 163, 81, 41, 20, 10, 5, 3, 1, 0, 0);
        variable v_x, v_y, v_xs, v_ys : signed(17 downto 0);
        variable v_n : unsigned(3 downto 0);
        variable v_ls : boolean;
        variable v_za : unsigned(15 downto 0);
        variable v_p  : signed(21 downto 0);
    begin
        if rising_edge(clk) then
            v_n := q16 + 1;
            v_ls := s_gav_sr(0) = '1' and s_gav_sr(1) = '0';
            if v_ls then
                q16 <= (others => '0');
                cq_ld <= '1'; cq_x <= '0'; cq_r <= '0'; cq_y <= '0';
            else
                q16 <= v_n;
                cq_ld <= '0'; cq_x <= '0'; cq_r <= '0'; cq_y <= '0';
                if v_n = 0 then cq_ld <= '1';
                elsif v_n <= 8 then cq_x <= '1'; cq_y <= '1';
                elsif v_n = 9 then cq_r <= '1';
                else cq_y <= '1'; end if;
            end if;
            if v_n <= 8 then cq_shx <= resize(v_n - 1, 3); else cq_shx <= "000"; end if;
            if v_n <= 8 then cq_shy <= resize(v_n - 1, 3); else cq_shy <= resize(v_n - 10, 3); end if;
            if v_n = 0 then cq_ai <= "0000"; elsif v_n <= 8 then cq_ai <= v_n - 1; else cq_ai <= v_n - 2; end if;
            -- x, y (Q.4 virtual px; the left half pre-rotated by a half turn)
            v_x := cu_x; v_y := cu_y;
            v_xs := shift_right(v_x, to_integer(cq_shy)); v_ys := shift_right(v_y, to_integer(cq_shx));
            if cq_x = '1' then
                if v_y(17) = '0' then cu_x <= v_x + v_ys; else cu_x <= v_x - v_ys; end if;
            elsif cq_ld = '1' then
                cu_x <= resize(b_x, 18) xor (17 downto 0 => b_x(16));
            elsif cq_r = '1' then
                cu_x <= shift_right(v_x, 8);
            end if;
            if cq_y = '1' then
                if v_y(17) = '0' then cu_y <= v_y - v_xs; else cu_y <= v_y + v_xs; end if;
            elsif cq_ld = '1' then
                cu_y <= resize(shift_right(l_y, 8), 18) xor (17 downto 0 => b_x(16));
            end if;
            -- z: In, the angle (one adder: +- the arctangent); Out, the strip's ramp (line start Z0, + dz a sample)
            if c_out = '1' then v_za := c_dz;
            elsif v_y(17) = '0' then v_za := to_unsigned(C_ATN(to_integer(cq_ai)), 16);
            else v_za := to_unsigned(65536 - C_ATN(to_integer(cq_ai)), 16); end if;
            if c_out = '1' then
                if v_ls then cu_z <= c_z0;
                elsif q16 = 0 then cu_z <= cu_z + v_za; end if;
            elsif cq_y = '1' then
                cu_z <= cu_z + v_za;
            elsif cq_ld = '1' then
                if b_x(16) = '1' then cu_z <= to_unsigned(32768, 16); else cu_z <= (others => '0'); end if;
            end if;
            if q16 = 9 then pg_x <= cu_x; end if;
            -- theta - T: the finished sample's angle (or the strip's ramp)
            if q16 = 0 then ux <= cu_z - c_T; end if;
            -- log2 of the radius: normalise to bit 16 (shifts of 4, 2, 1)
            if q16 = 10 then
                lg_v <= unsigned(pg_x(16 downto 0)); lg_c <= (others => '0');
            elsif q16 >= 11 or q16 <= 2 then
                if lg_v(16 downto 13) = "0000" and lg_c <= 12 then
                    lg_v <= lg_v(12 downto 0) & "0000"; lg_c <= lg_c + 4;
                elsif lg_v(16 downto 15) = "00" and lg_c <= 14 then
                    lg_v <= lg_v(14 downto 0) & "00"; lg_c <= lg_c + 2;
                elsif lg_v(16) = '0' and lg_c <= 15 then
                    lg_v <= lg_v(15 downto 0) & '0'; lg_c <= lg_c + 1;
                end if;
            end if;
            if q16 = 3 then
                lg_m <= lg_v(15 downto 6);
                lg_cr <= C_ZT_LOGC(to_integer(lg_v(15 downto 10)));
                lg_e <= to_unsigned(20, 5) - lg_c;
            end if;
            if q16 = 4 then
                lg_l <= (lg_e & "0000000000") + resize(lg_m, 16) + resize(lg_cr, 16);
            end if;
            -- V = (Lrf - L) x KN >> 12: radix-4 serial multiply, right-shift form (7 steps, q16 6 .. 12)
            if q16 = 5 then
                lm_mc <= shift_left(resize(signed(resize(c_lrf, 17)) - signed(resize(lg_l, 17)), 19), 2);
                lm_mp <= c_kn;
                lm_acc <= (others => '0');
            elsif q16 >= 6 and q16 <= 12 then
                v_p := resize(lm_acc, 22);
                if lm_mp(0) = '1' then v_p := v_p + resize(lm_mc, 22); end if;
                if lm_mp(1) = '1' then v_p := v_p + shift_left(resize(lm_mc, 22), 1); end if;
                lm_acc <= v_p(21 downto 2);
                lm_mp <= "00" & lm_mp(13 downto 2);
            end if;
            if q16 = 13 then
                if c_out = '1' then
                    iv_new <= resize(shift_right(l_ov, 6), 17) - signed(resize(c_b, 17));
                else
                    iv_new <= resize(lm_acc, 17);
                end if;
            end if;
            -- the interpolators
            if q16 = 15 then
                ua_acc <= u_prev & "0000";
                ua_d <= signed(ux - u_prev);
                u_prev <= ux;
                iv_acc <= shift_left(resize(iv_prev, 21), 4);
                iv_d <= iv_new - iv_prev;
                iv_prev <= iv_new;
            else
                ua_acc <= ua_acc + unsigned(resize(ua_d, 20));
                iv_acc <= iv_acc + resize(iv_d, 21);
            end if;
            -- the AA unit A (Q.10 cell units per 1/8 pixel): In, 2 ^ ((CA - log2 r) / 1024) (the map is conformal:
            -- |grad U| = |grad V|); Out, the engine's constant.  1 .. 255; copies for the run dilation (4A), the window
            -- rim (12 + 13A) and keylines (12 + 8A)
            if q16 = 5 then
                ag_e <= signed(resize(c_ca, 17)) - signed(resize(lg_l, 17));
            end if;
            if q16 = 6 then
                if c_out = '1' then ag_a <= c_aout;
                elsif ag_e(16) = '1' then ag_a <= to_unsigned(1, 8);
                elsif ag_e(15 downto 13) /= "000" then ag_a <= to_unsigned(255, 8);
                else ag_a <= f_aexp(unsigned(ag_e(12 downto 8))); end if;
            end if;
            if q16 = 8 then
                ag_h60 <= shift_left(resize(ag_a, 10), 2);
            end if;
            if q16 = 9 then
                ag_r61 <= shift_left(resize(ag_a, 12), 3) + shift_left(resize(ag_a, 12), 2) + resize(ag_a, 12) + 12;
            end if;
            if q16 = 12 then
                ag_k64 <= shift_left(resize(ag_a, 12), 3) + 12;
            end if;
        end if;
    end process p_cordic;

    ---------------------------------------------------------------------------
    -- Pixel path: cells, poses, figure rows, windows, streaks, distances (stages 52 .. 66)
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_v   : signed(16 downto 0);
        variable v_vo  : unsigned(15 downto 0);
        variable v_pa, v_pb, v_pu : unsigned(20 downto 0);
        variable v_ps  : unsigned(2 downto 0);
        variable v_xu, v_yu : signed(6 downto 0);
        variable v_c4, v_s4 : signed(3 downto 0);
        variable v_a12 : signed(11 downto 0);
        variable v_x, v_y : signed(10 downto 0);
        variable v_m12 : unsigned(11 downto 0);
        variable v_w, v_w1 : std_logic_vector(39 downto 0);
        variable v_s0, v_e0, v_s1, v_e1 : unsigned(5 downto 0);
        variable v_l0, v_l1 : unsigned(1 downto 0);
        variable v_S, v_E, v_a, v_b, v_d1 : signed(11 downto 0);
        variable v_sm : std_logic_vector(2 downto 0);
        variable v_fig, v_win : std_logic;
        variable v_lit : std_logic_vector(2 downto 0);
        variable v_dl : t_slot12;
        variable v_hi : unsigned(3 downto 0);
        variable v_c10 : unsigned(9 downto 0);
        variable v_sx : std_logic;
        variable v_hw : signed(10 downto 0);
        variable v_kd : unsigned(3 downto 0);
        variable v_q  : signed(14 downto 0);
        variable v_q0, v_q1, v_q2, v_q3 : unsigned(1 downto 0);
        variable v_db3 : signed(2 downto 0);
        variable v_p7 : signed(6 downto 0);
        variable v_t7, v_b7 : signed(6 downto 0);
        variable v_db6 : signed(5 downto 0);
        variable v_p10 : signed(9 downto 0);
        variable v_v11 : signed(10 downto 0);
        variable v_tt : unsigned(7 downto 0);
        variable v_n  : unsigned(1 downto 0);
        variable v_on : std_logic_vector(6 downto 0);
        variable v_w11 : signed(10 downto 0);
        variable v_nv12 : std_logic_vector(11 downto 0);
        variable v_st, v_sw : std_logic;
        variable v_sl : unsigned(1 downto 0);
    begin
        if rising_edge(clk) then
            -- 52: theta - T (S7 Vernier: alternate rings a quarter frame + the creep round either way), V, zone tests
            v_vo := (others => '0');
            if c_vern = '1' then
                if iv_acc(14) = '1' then v_vo := c_vo; else v_vo := c_nvo; end if;
            end if;
            p52_t <= ua_acc(19 downto 4) + v_vo;
            v_v := iv_acc(20 downto 4);
            p52_v <= v_v;
            if v_v < -signed(resize(c_b, 17)) then p52_tab <= '1'; else p52_tab <= '0'; end if;
            p52_neg <= v_v(16);
            if v_v(16) = '0' and (v_v(15 downto 14) /= "00" or unsigned(v_v(13 downto 10)) >= c_kmx) then p52_hub <= '1';
            else p52_hub <= '0'; end if;
            -- 53: U = N (theta - T) (Q.16 frames: shift-adds, N = 2^(a + 2) + 2^b) -> the frame, u; ring index, v, zones
            case c_na is
                when "00"   => v_pa := shift_left(resize(p52_t, 21), 2);
                when "01"   => v_pa := shift_left(resize(p52_t, 21), 3);
                when others => v_pa := shift_left(resize(p52_t, 21), 4);
            end case;
            case c_nb is
                when "00"   => v_pb := (others => '0');
                when "01"   => v_pb := shift_left(resize(p52_t, 21), 1);
                when "10"   => v_pb := shift_left(resize(p52_t, 21), 2);
                when others => v_pb := shift_left(resize(p52_t, 21), 3);
            end case;
            v_pu := v_pa + v_pb;
            p53_f <= v_pu(20 downto 16);
            p53_ufr <= v_pu(15 downto 6);
            if p52_v(16 downto 14) /= "000" then p53_k <= "1111"; else p53_k <= unsigned(p52_v(13 downto 10)); end if;
            -- (V < -1024: the table far out; v forced so the disc-edge distance stays far)
            if p52_v(16) = '1' and p52_v(15 downto 10) /= "111111" then p53_vl <= (others => '0');
            else p53_vl <= unsigned(p52_v(9 downto 0)); end if;
            p53_zt <= p52_tab; p53_zr <= p52_neg and not p52_tab; p53_zh <= p52_hub;
            p53_zg <= not p52_neg and not p52_hub;
            -- 54: the cell: zone, ring, u, v from the hub outward; slot age; the sector table address
            pz(54) <= p53_zt & p53_zr & p53_zh & p53_zg;
            pk(54) <= p53_k;
            pu(54) <= p53_ufr;
            pv(54) <= not p53_vl;
            p54_a1 <= signed(resize(p53_f, 6)) - signed(resize(c_fref, 6));
            for i in 55 to 69 loop pz(i) <= pz(i - 1); pk(i) <= pk(i - 1); end loop;
            for i in 55 to 64 loop pu(i) <= pu(i - 1); pv(i) <= pv(i - 1); end loop;
            -- 55: slot age (f - fref mod N); rows (v x 15)
            if p54_a1 < 0 then p55_a <= unsigned(resize(p54_a1 + signed(resize(c_nn, 6)), 5));
            else p55_a <= unsigned(p54_a1(4 downto 0)); end if;
            p55_vf <= shift_left(resize(pv(54), 14), 4) - resize(pv(54), 14);
            -- 56: the picture slot, the sector word (cos, sin, the two pose sequences), row j and its sixteenths
            pslot(56) <= c_s(3 downto 0) - p55_a(3 downto 0);
            p56_wt <= rf_q;
            pj(56) <= p55_vf(13 downto 10); pt(56) <= p55_vf(9 downto 6);
            for i in 57 to 60 loop pslot(i) <= pslot(i - 1); pj(i) <= pj(i - 1); pt(i) <= pt(i - 1); end loop;
            -- 57: live flag; figure ROM addresses (rows j and j + 1 from the even / odd banks); the window rotation
            --     products ((u, v) - 1/2 in 1/128 cell x Q.3 cos / sin)
            plive(57) <= c_live(to_integer(pslot(56)));
            for i in 58 to 66 loop plive(i) <= plive(i - 1); end loop;
            if pk(56)(1 downto 0) = "11" then p57_ps <= unsigned(p56_wt(7 downto 5)); else p57_ps <= unsigned(p56_wt(6 downto 4)); end if;
            v_xu := signed((not pu(56)(9)) & pu(56)(8 downto 3));
            v_yu := signed((not pv(56)(9)) & pv(56)(8 downto 3));
            -- (cos, sin = sign | magnitude: |c| x, |s| x as gated shift-adds; the signs fold into the next stage:
            --  px = sc (|c| y - sc ss |s| x), py = sc (|c| x + sc ss |s| y))
            -- (the cross terms' sign folds into the operand as ones' complement: px = m2 + m1, py = m3 + m4)
            v_sx := p56_wt(15) xor p56_wt(11);
            p57_m1 <= f_mul3(v_xu xor (6 downto 0 => not v_sx), unsigned(p56_wt(10 downto 8)));
            p57_m2 <= f_mul3(v_yu, unsigned(p56_wt(14 downto 12)));
            p57_m3 <= f_mul3(v_xu, unsigned(p56_wt(14 downto 12)));
            p57_m4 <= f_mul3(v_yu xor (6 downto 0 => v_sx), unsigned(p56_wt(10 downto 8)));
            psc(57) <= p56_wt(15);
            for i in 58 to 60 loop psc(i) <= psc(i - 1); end loop;
            -- 58: figure ROM addresses (rows j and j + 1 from the even / odd banks: words at 59); the rotated offsets over
            --     the common sign (Q.10 cell units x 7/8)
            fe_a <= pk(57)(2 downto 0) & p57_ps & resize(shift_right(pj(57) + 1, 1), 3);
            fo_a <= pk(57)(2 downto 0) & p57_ps & pj(57)(3 downto 1);
            p58_px <= resize(p57_m2, 12) + resize(p57_m1, 12); p58_py <= resize(p57_m3, 12) + resize(p57_m4, 12);
            -- 59: |offsets|; texel offsets (Q.4 texels, x 0.625, over the common sign)
            v_a12 := p58_px xor (11 downto 0 => p58_px(11)); p59_ax <= unsigned(v_a12(10 downto 0));
            v_a12 := p58_py xor (11 downto 0 => p58_py(11)); p59_ay <= unsigned(v_a12(10 downto 0));
            p59_dx <= resize(shift_right(p58_px, 1) + shift_right(p58_px, 3), 11);
            p59_dy <= resize(shift_right(p58_py, 1) + shift_right(p58_py, 3), 11);
            -- 60: max / min; texel coordinates (256 +- d in 9 bits: the sign folds in as ones' complement, + 256 is the
            --     top bit; the window keeps |d| < 256); the rows' slots (the figure words straight from the ROMs)
            if p59_ax > p59_ay then p60_mx <= p59_ax; p60_mn <= p59_ay; else p60_mx <= p59_ay; p60_mn <= p59_ax; end if;
            v_x := p59_dx xor (10 downto 0 => psc(59));
            p60_tx <= unsigned(v_x(8 downto 0)) xor "100000000";
            v_y := p59_dy xor (10 downto 0 => psc(59));
            p60_ty <= unsigned(v_y(8 downto 0)) xor "100000000";
            if pj(59)(0) = '0' then v_w := fe_q; v_w1 := fo_q; else v_w := fo_q; v_w1 := fe_q; end if;
            p60_pa <= resize(C_ZT_PAT(to_integer(unsigned(v_w(39 downto 36)))), 6);
            p60_pb <= resize(C_ZT_PAT(to_integer(unsigned(v_w1(39 downto 36)))), 6);
            for i in 0 to 2 loop
                p60_s0(i) <= unsigned(v_w(35 - 12 * i downto 30 - 12 * i)); p60_e0(i) <= unsigned(v_w(29 - 12 * i downto 24 - 12 * i));
                p60_s1(i) <= unsigned(v_w1(35 - 12 * i downto 30 - 12 * i)); p60_e1(i) <= unsigned(v_w1(29 - 12 * i downto 24 - 12 * i));
            end loop;
            -- (the comb: distance of v from the centre of its strand, 7 strands a ring)
            v_c10 := (shift_left(pv(59), 3) - pv(59)) xor "1000000000";                -- (7 v mod 1024) - 512
            if v_c10(9) = '1' then p60_cc <= '0' & not v_c10(8 downto 0); else p60_cc <= '0' & v_c10(8 downto 0); end if;
            -- 61: the window's distance max(M, 7/8 M + m / 2) - r (Out: the square, M - r); ring addresses; bilinear
            --     weights (eighths); run ends interpolated between rows (Q.10 of the cell; quarters of a row); u -+ the
            --     dilation; the streak's reach (the comb's half width less the strand distance, << the taper shift);
            --     the window's half run hw(|v - 512|)
            v_m12 := resize(p60_mx, 12) - resize(shift_right(p60_mx, 3), 12) + resize(shift_right(p60_mn, 1), 12);
            if c_out = '1' or v_m12 < resize(p60_mx, 12) then v_m12 := resize(p60_mx, 12); end if;
            p61_d <= signed(v_m12) - signed(resize(c_rc, 12));
            -- bank (x parity p, y parity q) holds the texel of {x0, x0 + 1} with x parity p: index (x0 + 1 - p) / 2
            rg_a0 <= pslot(60) & resize(shift_right(resize(p60_ty(8 downto 4), 6) + 1, 1), 4)
                               & resize(shift_right(resize(p60_tx(8 downto 4), 6) + 1, 1), 4);
            rg_a1 <= pslot(60) & resize(shift_right(resize(p60_ty(8 downto 4), 6) + 1, 1), 4) & p60_tx(8 downto 5);
            rg_a2 <= pslot(60) & p60_ty(8 downto 5) & resize(shift_right(resize(p60_tx(8 downto 4), 6) + 1, 1), 4);
            rg_a3 <= pslot(60) & p60_ty(8 downto 5) & p60_tx(8 downto 5);
            pwx(61) <= p60_tx(3 downto 1); pwy(61) <= p60_ty(3 downto 1);
            pxp(61) <= p60_tx(4); pyp(61) <= p60_ty(4);
            for i in 62 to 64 loop pwx(i) <= pwx(i - 1); pwy(i) <= pwy(i - 1); end loop;
            for i in 62 to 63 loop pxp(i) <= pxp(i - 1); pyp(i) <= pyp(i - 1); end loop;
            -- (run ends between the rows in quarters t: 4 s0 + t (s1 - s0) = s0 + 2 X + Z, X = s(t >= 2), Z = s(t odd);
            --  the slot's layer from row j unless that row's run is empty; its streak flag)
            v_sm := std_logic_vector(C_ZT_SMASK(to_integer(pk(60)(2 downto 0))));
            for i in 0 to 2 loop
                if pt(60)(3) = '1' then v_s0 := p60_s1(i); v_e0 := p60_e1(i); else v_s0 := p60_s0(i); v_e0 := p60_e0(i); end if;
                if pt(60)(2) = '1' then v_s1 := p60_s1(i); v_e1 := p60_e1(i); else v_s1 := p60_s0(i); v_e1 := p60_e0(i); end if;
                p61_S(i) <= resize(p60_s0(i), 8) + shift_left(resize(v_s0, 8), 1) + resize(v_s1, 8);
                p61_E(i) <= resize(p60_e0(i), 8) + shift_left(resize(v_e0, 8), 1) + resize(v_e1, 8);
                if p60_e0(i) > p60_s0(i) then v_l0 := p60_pa(5 - 2 * i downto 4 - 2 * i);
                else v_l0 := p60_pb(5 - 2 * i downto 4 - 2 * i); end if;
                p61_l(i) <= v_l0;
                p61_sv(i) <= '0';
                if v_l0 /= "11" and c_sh /= 0 then
                    if v_sm(to_integer(v_l0)) = '1' then p61_sv(i) <= '1'; end if;
                end if;
            end loop;
            p61_uph <= signed(resize(pu(60), 12)) + signed(resize(ag_h60, 12));
            p61_umh <= signed(resize(pu(60), 12)) - signed(resize(ag_h60, 12));
            v_w11 := signed(resize(c_hw0, 11)) - signed(resize(p60_cc, 11));
            p61_w <= shift_left(resize(v_w11, 13), to_integer(c_ts));
            if pz(60)(0) = '1' and resize(p60_cc, 10) < resize(c_gw, 10) then p61_gr <= '1'; else p61_gr <= '0'; end if;
            v_c10 := pv(60) xor "1000000000";                                           -- v - 512
            if v_c10(9) = '1' then v_hi := not v_c10(8 downto 5); else v_hi := v_c10(8 downto 5); end if;
            p61_hw <= C_ZT_HW(to_integer(v_hi));
            -- 62: the window (inside; its rim); per-slot inside tests (dilated half a pixel); the streak ahead of each
            --     run (this cell only)
            if pz(61)(0) = '1' and (pk(61)(0) = '0' or c_film = '1') and plive(61) = '1' and c_rc /= 0 then v_win := '1';
            else v_win := '0'; end if;
            if v_win = '1' and p61_d < 0 then p62_in <= '1'; else p62_in <= '0'; end if;
            v_a := p61_d xor (11 downto 0 => p61_d(11));                               -- |d| (ones' complement)
            if v_win = '1' and resize(v_a, 13) <= signed(resize(ag_r61, 13)) then p62_wr <= '1'; else p62_wr <= '0'; end if;
            if pz(61)(0) = '1' and not (v_win = '1' and c_hide = '1') then v_fig := '1'; else v_fig := '0'; end if;
            for i in 0 to 2 loop
                v_S := signed(shift_left(resize(p61_S(i), 12), 2)); v_E := signed(shift_left(resize(p61_E(i), 12), 2));
                if v_S <= p61_uph and v_E >= p61_umh and v_fig = '1' then p62_lit(i) <= '1'; else p62_lit(i) <= '0'; end if;
                p62_a(i) <= v_S - signed(resize(pu(61), 12));
                if p61_S(i) > p61_E(i) or p61_sv(i) = '0' or v_fig = '0' then
                    p62_vs(i) <= '0';
                else
                    p62_vs(i) <= '1';
                end if;
            end loop;
            p62_l <= p61_l;
            p62_gr <= p61_gr;
            if p61_w < signed(resize(c_sh, 13)) then p62_wm <= p61_w; else p62_wm <= signed(resize(c_sh, 13)); end if;
            p62_wd <= resize(to_signed(512, 12) - signed(resize(p61_hw, 12)) - signed(resize(pu(61), 12)), 13);
            if pz(61)(0) = '1' and (pk(61)(0) = '0' or c_film = '1') and plive(61) = '1' and c_rc /= 0 and p61_hw /= 0
               and c_sh /= 0 then
                p62_wv <= '1';
            else
                p62_wv <= '0';
            end if;
            -- 63: the bilinear samples (fabric); per layer: any of its slots lit; the streak: any run (or the window's)
            --     behind the pixel within reach (the comb narrows with the distance, so any = the nearest); its layer
            p63_r00 <= unsigned(rg_q0); p63_r01 <= unsigned(rg_q1); p63_r10 <= unsigned(rg_q2); p63_r11 <= unsigned(rg_q3);
            for l in 0 to 2 loop
                v_lit(l) := '0';
                for i in 0 to 2 loop
                    if p62_l(i) = l and p62_lit(i) = '1' then v_lit(l) := '1'; end if;
                end loop;
            end loop;
            pll(63) <= v_lit;
            v_st := '0'; v_sw := '0'; v_sl := "00";
            if p62_wv = '1' and p62_wd > 0 and p62_wd <= p62_wm then v_st := '1'; v_sw := '1'; end if;
            for i in 2 downto 0 loop
                if p62_vs(i) = '1' and p62_a(i) > 0 and resize(p62_a(i), 13) <= p62_wm then
                    v_st := '1'; v_sw := '0'; v_sl := p62_l(i);
                end if;
            end loop;
            if v_st = '0' and p62_gr = '1' then v_st := '1'; v_sw := '1'; end if;        -- P12 above half: grooves
            p63_st <= v_st; p63_sw <= v_sw; p63_sl <= v_sl;
            pin(63) <= p62_in; pwr(63) <= p62_wr;
            for i in 64 to 65 loop pin(i) <= pin(i - 1); pwr(i) <= pwr(i - 1); pll(i) <= pll(i - 1); end loop;
            -- 64: bilinear rows (v00 = the texel (x0, y0): bank (x0 parity, y0 parity)); the streak's nearest;
            --     the hub's V above its edge; keyline, rim and comb terms
            if pxp(63) = '0' then
                if pyp(63) = '0' then v_q0 := p63_r00; v_q1 := p63_r01; v_q2 := p63_r10; v_q3 := p63_r11;
                else v_q0 := p63_r10; v_q1 := p63_r11; v_q2 := p63_r00; v_q3 := p63_r01; end if;
            else
                if pyp(63) = '0' then v_q0 := p63_r01; v_q1 := p63_r00; v_q2 := p63_r11; v_q3 := p63_r10;
                else v_q0 := p63_r11; v_q1 := p63_r10; v_q2 := p63_r01; v_q3 := p63_r00; end if;
            end if;
            v_db3 := signed(resize(v_q1, 3)) - signed(resize(v_q0, 3));
            v_p7 := v_db3 * signed('0' & pwx(63));
            v_t7 := shift_left(signed(resize(v_q0, 7)), 3) + v_p7;
            p64_top <= unsigned(v_t7(4 downto 0));
            v_db3 := signed(resize(v_q3, 3)) - signed(resize(v_q2, 3));
            v_p7 := v_db3 * signed('0' & pwx(63));
            v_b7 := shift_left(signed(resize(v_q2, 7)), 3) + v_p7;
            p64_bot <= unsigned(v_b7(4 downto 0));
            p64_st <= p63_st;
            if p63_sw = '1' then p64_sk <= to_unsigned(10, 4); else p64_sk <= 13 + resize(p63_sl, 4); end if;
            v_kd := pk(63) - c_kmx;
            p64_vh <= v_kd & (not pv(63)(9 downto 4));
            v_nv12 := "11" & std_logic_vector(not pv(63));                             -- -v - 1
            p64_dr <= signed(resize(c_b, 12)) + signed(v_nv12);                         -- B - 1 - v = -(V + B) - 1
            -- (keylines: the disc edge's in the table and the rim's outer half, else the ring edges': min(fV, 1024 - fV)
            --  <= K, i.e. v < K or 1023 - v <= K; the rim slot; v = pv = 1023 - (V & 1023))
            if pz(63)(3) = '1' or (pz(63)(2) = '1' and pv(63) >= c_b(9 downto 1)) then p64_ue <= '1'; else p64_ue <= '0'; end if;
            if resize(pv(63), 12) < ag_k64 then p64_k1 <= '1'; else p64_k1 <= '0'; end if;
            if resize(not pv(63), 12) <= ag_k64 then p64_k2 <= '1'; else p64_k2 <= '0'; end if;
            if pv(63) >= c_slo and pv(63) <= c_shi and signed(resize(pu(63), 12)) >= c_s461 and pu(63) <= 563 then
                p64_sl <= '1';
            else
                p64_sl <= '0';
            end if;
            -- 65: the tone value; hub discs; the rim slot (and its streak); keylines; the streak's tapered comb
            v_db6 := signed(resize(p64_bot, 6)) - signed(resize(p64_top, 6));
            v_p10 := v_db6 * signed('0' & pwy(64));
            v_v11 := shift_left(signed(resize(p64_top, 11)), 3) + resize(v_p10, 11);
            p65_val <= unsigned(v_v11(7 downto 0));
            if p64_vh >= c_t1 then p65_h1 <= '1'; else p65_h1 <= '0'; end if;
            if p64_vh >= c_t2 then p65_h2 <= '1'; else p65_h2 <= '0'; end if;
            if p64_vh >= c_t3 then p65_h3 <= '1'; else p65_h3 <= '0'; end if;
            p65_sl <= p64_sl;
            v_b := p64_dr xor (11 downto 0 => p64_dr(11));                             -- |B - 1 - v| (ones' complement)
            p65_ue <= p64_ue;
            if p64_ue = '1' then
                if resize(v_b, 13) <= signed(resize(ag_k64, 13)) then p65_kl <= '1'; else p65_kl <= '0'; end if;
            else
                if (pz(64)(1) = '1' and p64_vh >= 32) or (p64_k1 = '0' and p64_k2 = '0') then p65_kl <= '0';
                else p65_kl <= '1'; end if;
            end if;
            p65_st <= p64_st;
            p65_sk <= p64_sk;
            -- 66: the picture's tone key; the candidates' on flags by zone (0 keyline, 1 window rim, 2 picture,
            --     3 .. 5 layers 2 .. 0 / the rim slot / hub discs 3 .. 1, 6 streak)
            v_tt := p65_val + 32;
            p66_tk <= f_tkey(v_tt(7 downto 6));
            v_on := (others => '0');
            v_on(0) := p65_kl;
            if pz(65)(0) = '1' then
                v_on(1) := pwr(65); v_on(2) := pin(65);
                v_on(3) := pll(65)(2); v_on(4) := pll(65)(1); v_on(5) := pll(65)(0);
                v_on(6) := p65_st;
            elsif pz(65)(2) = '1' then
                v_on(3) := p65_sl;
            elsif pz(65)(1) = '1' then
                v_on(3) := p65_h3; v_on(4) := p65_h2; v_on(5) := p65_h1;
            end if;
            p66_on <= v_on; p66_ue <= p65_ue; p66_sk <= p65_sk;
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- Compose and colour (stages 67 .. 73): the top lit candidate's colour key -> colour id (block RAM, by zone
    -- and paper) -> the palette (block RAM, K5's ink sets folded in) -> Y, U, V
    ---------------------------------------------------------------------------
    p_col2 : process(clk)
        variable v_fi : integer range 0 to 15;
        variable v_zn : unsigned(3 downto 0);
        variable v_y  : unsigned(9 downto 0);
        variable v_cu, v_cv : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            -- 67: the top lit candidate -> its colour key (the picture: its tone)
            v_fi := 15;
            for i in 6 downto 0 loop
                if p66_on(i) = '1' then v_fi := i; end if;
            end loop;
            if v_fi = 2 then p67_fk <= p66_tk;
            else p67_fk <= f_ckey(pz(66), p66_ue, p66_sk, to_unsigned(v_fi, 4), c_film); end if;
            -- 68: colour id address: paper | zone | key  (id_qf: stage 69)
            if pz(67)(0) = '1' then v_zn := '0' & pk(67)(2 downto 0);
            elsif pz(67)(2) = '1' then v_zn := to_unsigned(8, 4);
            elsif pz(67)(1) = '1' then v_zn := to_unsigned(9, 4);
            else v_zn := to_unsigned(10, 4); end if;
            id_af <= c_night & v_zn & p67_fk;
            -- 70: palette address: paper | ink set | hue | shade  (pal_q: stage 71)
            pal_a <= c_night & c_ks & unsigned(id_qf(4 downto 0));
            -- 72: the colour word (fabric)
            p72_w <= pal_q;
            -- 73: unpack: luma = 64 + 11 x Y6, chroma 512 + 28 (C5 - 16); outside the generated avid: the ground
            v_y := resize(shift_left(resize(unsigned(p72_w(15 downto 10)), 10), 3) + shift_left(resize(unsigned(p72_w(15 downto 10)), 10), 1)
                   + resize(unsigned(p72_w(15 downto 10)), 10), 10);
            v_cu := to_signed(512, 12) + resize((signed(resize(unsigned(p72_w(9 downto 5)), 6)) - 16) * to_signed(28, 6), 12);
            v_cv := to_signed(512, 12) + resize((signed(resize(unsigned(p72_w(4 downto 0)), 6)) - 16) * to_signed(28, 6), 12);
            if s_gav_sr(C_CO - 3) = '1' then
                s_y79 <= to_unsigned(64, 10) + v_y; s_u79 <= unsigned(v_cu(9 downto 0)); s_v79 <= unsigned(v_cv(9 downto 0));
            else
                s_y79 <= to_unsigned(64, 10); s_u79 <= to_unsigned(512, 10); s_v79 <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_col2;

    ---------------------------------------------------------------------------
    -- Capture (source side): luma >> 4 (or the Osc's knot) summed along each 32-virtual-px cell of the centre
    -- square, the sums added into the column RAM (pipelined read-modify-write); at the first line of each cell
    -- row the finished row is read out, cut to four tones and written to the time ring (capture fields only)
    ---------------------------------------------------------------------------
    p_cap : process(clk)
        variable v_x  : signed(16 downto 0);
        variable v_cx : signed(12 downto 0);
        variable v_cy : signed(24 downto 0);
        variable v_n  : unsigned(15 downto 0);
        variable v_t  : unsigned(1 downto 0);
        variable v_a  : unsigned(9 downto 0);
        variable v_xi : unsigned(9 downto 0);
        variable v_h  : std_logic;
        variable v_dx : signed(11 downto 0);
        variable v_yy : signed(23 downto 0);
        variable v_xs : signed(11 downto 0);
        variable v_bk : std_logic_vector(1 downto 0);
        variable v_row : unsigned(5 downto 0);
        variable v_i  : integer range 0 to 3;
    begin
        if rising_edge(clk) then
            rg_we <= "0000"; col_we <= '0'; k_em <= '0';
            k_avq <= data_in.avid;
            -- the coming line's Y + 512 (Q.12): the beam's Y steps at the generated avid start, after the source's rise
            k_ny <= resize(l_y, 25) + signed(resize(m_vs & "0000", 25)) + to_signed(512 * 4096, 25);
            -- line start (source avid rise): the line's cell row, the first line of a row
            if data_in.avid = '1' and k_avq = '0' then
                v_cy := k_ny;
                if v_cy < 0 or v_cy(24 downto 17) > 32 then v_row := (others => '1');
                else v_row := unsigned(v_cy(22 downto 17)); end if;
                k_cy <= v_row;
                -- (the Osc: a new cell row keeps the crossings of its first line and of the last row's)
                if v_row /= k_cy then k_xq <= k_xr; k_xr <= k_xi; end if;
                k_cyl <= k_cy;
            end if;
            if k_cy /= k_cyl then k_rowst <= '1'; else k_rowst <= '0'; end if;
            -- the Osc: four crossings a line (computed in the hblank from the coming line's Y), |X - x_i| < 20
            k_hsq <= data_in.hsync_n;
            if k_hsq = '1' and data_in.hsync_n = '0' then
                k_os <= "001";
                k_yq <= unsigned(k_ny(21 downto 12));
            elsif k_os /= 0 then
                k_os <= k_os + 1;
                case to_integer(k_os) is
                    when 1 => v_a := resize(shift_right(k_yq, 2), 10);
                    when 2 => v_a := 512 - resize(shift_right(k_yq, 2), 10);
                    when 3 => v_a := 512 + resize(shift_right(k_yq, 2), 10);
                    when others => v_a := 0 - resize(shift_right(k_yq, 2), 10);
                end case;
                v_a := resize(shift_left(resize(v_a, 12), 1) + resize(v_a, 12) + resize(c_osp(15 downto 6), 12), 10);
                v_xs := to_signed(1023, 12) - abs(signed(resize(v_a & '0', 12)) - 1023);
                v_xi := unsigned(v_xs(9 downto 0));
                k_xi(to_integer(k_os) - 1) <= v_xi(9 downto 5);
                if k_os = 4 then k_os <= "000"; end if;
            end if;
            -- pixel (k_yin, k_avq): cell column from the beam's X (+512 virtual px, 32 a cell: the beam runs ~6 source px
            -- behind, a sixth of a cell), the luma
            k_yin <= unsigned(data_in.y);
            v_cx := resize(shift_right(b_x, 4), 13) + 512;
            if k_avq = '1' and v_cx >= 0 and v_cx < 1024 then k_cxa <= '0' & unsigned(v_cx(9 downto 5));
            else k_cxa <= (others => '1'); end if;
            k_yin2 <= k_yin;
            k_cx <= k_cxa;
            k_y6 <= k_yin2(9 downto 4);
            -- the cell sum (k_cx and k_y6 are the same pixel's)
            k_cxd <= k_cx;
            k_cm <= '0';
            if k_cx /= k_cxd then
                if k_cxd(5) = '0' and k_cy(5 downto 0) <= 32 then
                    k_cm <= '1'; k_cmx <= k_cxd(4 downto 0); k_cmh <= k_hacc;
                end if;
                k_hacc <= resize(k_y6, 11);
            else
                k_hacc <= k_hacc + k_y6;
            end if;
            -- read-modify-write: read, (re-register), add or restart, write
            col_ra <= k_cmx;
            -- (k_cmx and k_cmh hold for the next cell, 16 or more clocks)
            k_cm1 <= k_cm; k_cm2 <= k_cm1; k_cm3 <= k_cm2;
            k_old <= unsigned(col_q);
            -- the Osc's knot, one crossing a clock (k_cm .. k_cm3; k_cmx holds the cell): between its two rows' ends
            if k_cm = '1' then v_i := 0; elsif k_cm1 = '1' then v_i := 1; elsif k_cm2 = '1' then v_i := 2; else v_i := 3; end if;
            if (k_xq(v_i) <= k_cmx and k_cmx <= k_xr(v_i)) or (k_xr(v_i) <= k_cmx and k_cmx <= k_xq(v_i)) then v_h := '1';
            else v_h := '0'; end if;
            if k_cm = '1' then k_oh <= v_h; else k_oh <= k_oh or v_h; end if;
            if k_cm3 = '1' then
                col_wa <= k_cmx; col_we <= '1';
                if k_rowst = '1' then
                    col_wd <= std_logic_vector(resize(k_cmh, 16));
                    -- the finished row (k_cy - 1): four tones into the ring
                    if k_cy /= 0 and c_cap = '1' then
                        v_n := k_old;
                        v_t := "00";
                        if c_osc = '1' then
                            -- the Osc's knot: the cell lies on a crossing's path between this row's ends
                            if k_oh = '1' or v_h = '1' then v_t := "00"; else v_t := "11"; end if;
                        else
                            if resize(v_n, 17) >= m_th1 then v_t := "01"; end if;
                            if resize(v_n, 17) >= m_th2 then v_t := "10"; end if;
                            if resize(v_n, 17) >= m_th3 then v_t := "11"; end if;
                        end if;
                        rg_wd <= std_logic_vector(v_t);
                        rg_wa <= c_cslot & resize(shift_right(k_cy - 1, 1), 4) & k_cmx(4 downto 1);
                        v_bk := (k_cy(0) xor '1') & k_cmx(0);
                        case v_bk is
                            when "00"   => rg_we <= "0001";
                            when "01"   => rg_we <= "0010";
                            when "10"   => rg_we <= "0100";
                            when others => rg_we <= "1000";
                        end case;
                        k_em <= '1';
                    end if;
                else
                    col_wd <= std_logic_vector(k_old + resize(k_cmh, 16));
                end if;
            end if;
        end if;
    end process p_cap;

    ---------------------------------------------------------------------------
    -- Output filter store (the box input 8 pixels back) and conditioning: U and V through one
    -- [1 2 2 2 2 2 2 2 1]/16 box (two adjacent 8-sums, with the per-line resync), Y through [1 2 1]/4 about the
    -- box's centre (4 pixels back), luma 13/16, the blanking gate
    ---------------------------------------------------------------------------
    p_dl : process(clk)
    begin
        if rising_edge(clk) then
            s_dp <= s_dp + 1; s_dr <= s_dr + 1;
            s_qa <= da(to_integer(s_dr));
            da(to_integer(s_dp)) <= std_logic_vector(s_u79(9 downto 2)) & std_logic_vector(s_v79(9 downto 2));
            s_fa <= s_qa;
        end if;
    end process p_dl;

    p_out : process(clk)
        variable v_sc : unsigned(13 downto 0);
        variable v_dl : unsigned(9 downto 0);
        variable v_y  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            s_bah <= s_bah(6 downto 0) & s_gav_sr(C_CO - 2);
            -- box: stage 80 sums, stage 81 output
            if s_bah = "00000000" then
                -- (the resync: 7 x neutral + this clock's input, which the 8-back store holds too -- loading 8 x
                --  neutral dropped the line's first pixel and left -(its chroma - 512) / 8 on the whole line)
                s_bau <= to_unsigned(3584, 13) + s_u79; s_bav <= to_unsigned(3584, 13) + s_v79;
            else
                s_bau <= s_bau + s_u79 - shift_left(resize(unsigned(s_fa(15 downto 8)), 10), 2);
                s_bav <= s_bav + s_v79 - shift_left(resize(unsigned(s_fa(7 downto 0)), 10), 2);
            end if;
            s_baud <= s_bau; s_bavd <= s_bav;
            v_sc := resize(s_bau, 14) + s_baud; s_u81 <= v_sc(13 downto 4);
            v_sc := resize(s_bav, 14) + s_bavd; s_v81 <= v_sc(13 downto 4);
            -- luma: [1 2 1] about the box's centre
            s_yd(1) <= s_y79;
            for i in 2 to 6 loop s_yd(i) <= s_yd(i - 1); end loop;
            v_y := resize(s_yd(4), 12) + shift_left(resize(s_yd(5), 12), 1) + resize(s_yd(6), 12);
            s_y81 <= v_y(11 downto 2);
            -- 82: luma 13/16
            if s_y81 > 64 then v_dl := s_y81 - 64; else v_dl := (others => '0'); end if;
            s_y82 <= s_y81 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
            s_u82 <= s_u81; s_v82 <= s_v81;
            -- 83 (= C_LAT + 1): blanking gate
            if s_gav_sr(C_LAT - 2) = '1' then
                s_yo <= s_y82; s_uo <= s_u82; s_vo <= s_v82;
            else
                s_yo <= to_unsigned(64, 10); s_uo <= to_unsigned(512, 10); s_vo <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s_yo);
    data_out.u       <= std_logic_vector(s_uo);
    data_out.v       <= std_logic_vector(s_vo);
    data_out.hsync_n <= s_sy(C_LAT)(0);
    data_out.vsync_n <= s_sy(C_LAT)(1);
    data_out.field_n <= s_sy(C_LAT)(2);
    data_out.avid    <= s_gav_sr(C_LAT - 1);

end architecture zoetrope;
