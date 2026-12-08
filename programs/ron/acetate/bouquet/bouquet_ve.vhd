-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Bouquet v0.1.0 -- the per-field VECTOR ENGINE (bouquet.py assembles its microprogram and emulates it bit for bit).
--
--   Every vector instruction runs over the pendulums (elements: 32, or 24 at SD), two clocks an element (one
--   register-file read port: A, then B); instructions that read no B operand issue one element a clock, MUL one
--   every six (the serial multiplier).  One instruction is in flight at a time: the next one is fetched (and its
--   scalar read) while the last results drain, and starts once the pipeline is empty.  Scalar instructions run one
--   element through the same pipeline with their operands from the scalar store (UMEM 448..511).
--     RF    512 x 24   16 vector registers x 32 elements (R0..R3 = the pendulums' state; power-up = the hero)
--     UMEM  512 x 32   microcode 0..399, tables 400..447 (two 16-bit entries a word), scalars 448..511
--     CRAM  512 x 16   quarter sine, 1 / (1 + q), the films (ROM)
--   Units: operand stage P1 (add / subtract, compares, the selects); MUL = 18 x 18, a radix-8 Booth digit of the
--   B factor a clock (lowest first; 3 A made at P1) for six clocks, then shifted by w <= 15 (rounding folded into
--   the accumulator add); FLT
--   (one's complement exponent); SIN / TAB (CRAM); DIV = one restoring divider loaded straight from a front end (|N|, |Q|, the
--   pre-shift; w = 9 asks only 9 quotient bits) that tests saturation on its own registers a clock after the load.  Every result goes through one write register
--   with one conditional negator.  OUTS / OUTR write the shape table / the trail ring from P1.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity bouquet_vdiv is
    port (
        clk     : in  std_logic;
        i_load  : in  std_logic;
        i_r0    : in  unsigned(14 downto 0);
        i_dlo   : in  unsigned(23 downto 0);
        i_aq    : in  unsigned(23 downto 0);
        i_neg   : in  std_logic;
        i_e     : in  unsigned(4 downto 0);
        i_cnt   : in  unsigned(4 downto 0);              -- quotient bits - 1
        o_busy  : out std_logic;
        o_rel   : out std_logic;                         -- four clocks before done (with done when saturated): the next element may issue
        o_done  : out std_logic;
        o_q     : out unsigned(23 downto 0);
        o_sat   : out std_logic;
        o_neg   : out std_logic;
        o_e     : out unsigned(4 downto 0)
    );
end entity bouquet_vdiv;

architecture rtl of bouquet_vdiv is
    signal r    : unsigned(23 downto 0) := (others => '0');
    signal dlo  : unsigned(23 downto 0) := (others => '0');
    signal aq   : unsigned(23 downto 0) := (others => '0');
    signal q    : unsigned(23 downto 0) := (others => '0');
    signal cnt  : unsigned(4 downto 0) := (others => '0');
    signal sat  : std_logic := '0';
    signal neg  : std_logic := '0';
    signal e    : unsigned(4 downto 0) := (others => '0');
    signal busy : std_logic := '0';
    signal done : std_logic := '0';
    signal first : std_logic := '0';                     -- the first clock after the load: the saturation test
begin
    o_busy <= busy;
    o_done <= done;
    o_rel  <= '1' when (busy = '1' and cnt = 5) or (done = '1' and sat = '1') else '0';
    o_q    <= q;
    o_sat  <= sat;
    o_neg  <= neg;
    o_e    <= e;

    p_div : process(clk)
        variable v_rn : unsigned(24 downto 0);
        variable v_df : unsigned(24 downto 0);
    begin
        if rising_edge(clk) then
            done  <= '0';
            first <= '0';
            if i_load = '1' then
                r    <= resize(i_r0, 24);
                dlo  <= i_dlo;
                aq   <= i_aq;
                sat  <= '0';
                neg  <= i_neg;
                e    <= i_e;
                q    <= (others => '0');
                cnt  <= i_cnt;
                busy <= '1';
                first <= '1';
            elsif busy = '1' then
                -- one quotient bit a clock (also on the saturation clock: that result is replaced)
                v_rn := r & dlo(23);
                v_df := v_rn - ('0' & aq);
                if v_df(24) = '0' then
                    r <= v_df(23 downto 0); q <= q(22 downto 0) & '1';
                else
                    r <= v_rn(23 downto 0); q <= q(22 downto 0) & '0';
                end if;
                dlo <= dlo(22 downto 0) & '0';
                if cnt = 0 then busy <= '0'; done <= '1'; end if;
                cnt <= cnt - 1;
                -- the loaded remainder >= |Q|: the quotient overflows its bits, so saturate now
                if first = '1' and r >= aq then
                    sat <= '1'; busy <= '0'; done <= '1';
                end if;
            end if;
        end if;
    end process p_div;
end architecture rtl;

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.bouquet_pkg.all;

entity bouquet_ve is
    port (
        clk     : in  std_logic;
        i_rst   : in  std_logic;                          -- watchdog: restart from address 0
        i_go    : in  std_logic;                          -- releases WAIT (the geometry pass)
        i_lanes : in  std_logic;                          -- '1': 24 elements (SD), else 32
        i_light : in  std_logic;                          -- TAB SEL: the Light byte
        i_pal   : in  unsigned(1 downto 0);               -- TAB PAL: the palette
        o_pidx  : out unsigned(4 downto 0);               -- IN: the port (its data registered by the caller)
        i_pdata : in  std_logic_vector(23 downto 0);
        o_owe   : out std_logic;                          -- OUT
        o_oidx  : out unsigned(1 downto 0);
        o_odata : out std_logic_vector(23 downto 0);
        o_st_we : out std_logic;                          -- shape table: word e x 16 + w (combinational)
        o_st_wa : out unsigned(8 downto 0);
        o_st_wd : out std_logic_vector(31 downto 0);
        o_rg_we : out std_logic;                          -- trail ring: e x 8 + slot (combinational)
        o_rg_wa : out unsigned(7 downto 0);
        o_rg_wd : out std_logic_vector(31 downto 0);
        o_rg_ra : out unsigned(7 downto 0);
        i_rg_q  : in  std_logic_vector(31 downto 0);
        o_gend  : out std_logic;                          -- the geometry pass is done (pulse)
        o_geo   : out std_logic;                          -- WAIT released .. GEND (the shape table is rewritten)
        o_wait  : out std_logic;                          -- parked at WAIT
        o_dbg   : out std_logic_vector(15 downto 0);      -- (test benches: pc, state)
        o_dbgw  : out std_logic_vector(33 downto 0)       -- (test benches: the register-file write)
    );
end entity bouquet_ve;

architecture rtl of bouquet_ve is
    attribute no_rw_check : boolean;
    attribute fsm_encoding : string;

    -- opcodes
    constant OP_ADD  : unsigned(3 downto 0) := x"0";
    constant OP_MUL  : unsigned(3 downto 0) := x"1";
    constant OP_MNX  : unsigned(3 downto 0) := x"2";
    constant OP_CSG  : unsigned(3 downto 0) := x"3";
    constant OP_DIV  : unsigned(3 downto 0) := x"4";
    constant OP_FLT  : unsigned(3 downto 0) := x"5";
    constant OP_SIN  : unsigned(3 downto 0) := x"6";
    constant OP_TAB  : unsigned(3 downto 0) := x"7";
    constant OP_IDX  : unsigned(3 downto 0) := x"8";
    constant OP_OUTS : unsigned(3 downto 0) := x"9";
    constant OP_OUTR : unsigned(3 downto 0) := x"A";
    constant OP_INR  : unsigned(3 downto 0) := x"B";
    constant OP_IN   : unsigned(3 downto 0) := x"C";
    constant OP_OUT  : unsigned(3 downto 0) := x"D";
    constant OP_MULI : unsigned(3 downto 0) := x"E";
    constant OP_CTL  : unsigned(3 downto 0) := x"F";

    -- memories
    signal umem    : t_c_bq_umem := C_BQ_UMEM;
    attribute no_rw_check of umem : signal is true;
    signal umem_ra, umem_wa : unsigned(8 downto 0) := (others => '0');
    signal umem_q  : std_logic_vector(31 downto 0) := (others => '0');
    signal umem_we : std_logic := '0';

    signal rf      : t_c_bq_rfi := C_BQ_RFI;
    attribute no_rw_check of rf : signal is true;
    signal rf_ra, rf_wa : unsigned(8 downto 0) := (others => '0');
    signal rf_q    : std_logic_vector(23 downto 0) := (others => '0');
    signal rf_we   : std_logic := '0';
    signal wr_d    : std_logic_vector(23 downto 0) := (others => '0');

    signal cr_a    : unsigned(8 downto 0) := (others => '0');
    signal cr_q    : std_logic_vector(15 downto 0) := (others => '0');
    signal cr_f    : std_logic_vector(15 downto 0) := (others => '0');

    -- sequencer
    type t_st is (S_F0, S_F1, S_F2, S_DEC, S_SV1, S_SV2, S_EXE, S_VLOOP, S_DLOOP, S_SCB, S_SCW,
                  S_TAB1, S_TAB2, S_TAB3, S_TAB4, S_IN1, S_IN2, S_IN3, S_OUT1, S_OUT2, S_OUT3, S_WAIT, S_TABA);
    signal st      : t_st := S_F0;
    attribute fsm_encoding of st : signal is "none";
    signal pc, lr  : unsigned(8 downto 0) := (others => '0');
    signal ir      : std_logic_vector(31 downto 0) := (others => '0');
    signal sv_n    : signed(23 downto 0) := (others => '0');
    signal go_pend : std_logic := '0';
    -- the write register's source, one-hot, decoded once per instruction at the issue
    signal w_t, w_flt, w_s1, w_sin, w_tb, w_tw, w_mul, w_dv, w_in, w_ts : std_logic := '0';
    signal st_exe  : std_logic := '0';   -- st = S_EXE, as its own flip-flop (the issue enable stays shallow)
    signal st_dec  : std_logic := '0';   -- st = S_DEC, likewise (the decode's enables stay shallow)
    signal x_rdy   : std_logic := '0';   -- the pipe and the divider have drained (a clock late: monotonic in S_EXE)
    signal geo     : std_logic := '0';
    signal gend    : std_logic := '0';
    signal waiting : std_logic := '0';
    signal tsel    : std_logic := '0';
    signal tab_idx : unsigned(6 downto 0) := (others => '0');          -- TAB: the index, registered at S_TAB3
    signal tdone   : std_logic := '0';

    -- the instruction in flight
    signal ex_sc   : std_logic := '0';
    signal ex_op   : unsigned(3 downto 0) := (others => '0');
    signal ex_d    : unsigned(5 downto 0) := (others => '0');
    signal ex_a, ex_b : unsigned(3 downto 0) := (others => '0');
    signal ex_w    : unsigned(4 downto 0) := (others => '0');
    signal ex_m    : std_logic_vector(3 downto 0) := (others => '0');
    signal ex_sv   : signed(23 downto 0) := (others => '0');
    signal ex_oa, ex_ob : unsigned(4 downto 0) := (others => '0');  -- element offsets (0, +1, -1 = 31)
    signal ex_tb   : unsigned(8 downto 0) := (others => '0');       -- TAB base (s x 8 + palette x 16)
    signal ex_fast : std_logic := '0';                              -- one element a clock (no B operand)
    signal ex_rb   : std_logic := '0';                              -- MUL rounding (w /= 0)
    signal ex_cls  : std_logic := '0';                              -- ADD / ADDI
    signal ex_mul  : std_logic := '0';                              -- vector MUL: six clocks an element
    signal ve_e    : unsigned(4 downto 0) := (others => '0');       -- element loop
    signal ph      : unsigned(2 downto 0) := (others => '0');       -- its clock
    signal e_last  : unsigned(4 downto 0) := (others => '1');       -- 31, or 23 at SD
    signal ex_start : std_logic := '0';

    -- pipeline
    type t_vp is array (1 to 15) of std_logic;
    signal vp      : t_vp := (others => '0');
    signal vp_in   : std_logic := '0';
    signal p1      : std_logic;                                     -- P1: vp(3), or vp(2) when fast
    signal s4, s5, s6 : std_logic := '0';                           -- the stages after P1
    signal p1cnt   : unsigned(4 downto 0) := (others => '0');       -- the element at P1
    signal wcnt    : unsigned(4 downto 0) := (others => '0');       -- the element being written
    signal x_a, x_b : signed(23 downto 0) := (others => '0');
    signal rg_h    : std_logic_vector(15 downto 0) := (others => '0');
    -- P1 results
    signal r_t     : signed(23 downto 0) := (others => '0');        -- A +- Q (ADD)
    signal r_neg   : std_logic := '0';
    signal r_s1    : signed(23 downto 0) := (others => '0');        -- MNX / CSG zero / INR / IDX
    signal f_x     : signed(23 downto 0) := (others => '0');
    signal f_e     : unsigned(3 downto 0) := (others => '0');
    signal s_neg   : std_logic_vector(1 to 3) := (others => '0');
    -- multiplier (serial: m_fb shifts three bits a clock into the partial product)
    signal m_fa    : signed(17 downto 0) := (others => '0');
    signal m_fa3   : signed(19 downto 0) := (others => '0');            -- 3 fa (the Booth digits +-3)
    signal m_bp    : std_logic := '0';                                  -- the last digit's top bit
    signal m_fb    : std_logic_vector(17 downto 0) := (others => '0');
    signal m_acc0, m_acc1 : signed(23 downto 0) := (others => '0');
    signal m_hi    : signed(18 downto 0) := (others => '0');            -- the product's running high part
    signal m_lo    : std_logic_vector(17 downto 0) := (others => '0');  -- and its finished low bits
    signal m_q     : signed(24 downto 0) := (others => '0');
    signal m_sum   : signed(23 downto 0) := (others => '0');
    -- divider: front end, one core
    signal fe_an, fe_aq : unsigned(23 downto 0) := (others => '0');
    signal fe_neg  : std_logic := '0';
    signal fe_e    : unsigned(4 downto 0) := (others => '0');
    signal dv_load : std_logic := '0';                               -- the core was loaded (a clock late)
    signal dv_ld   : std_logic := '0';                               -- the core loads (stage 4 of a DIV; registered at P1)
    signal dv_d39  : unsigned(38 downto 0);
    signal dv_r0   : unsigned(14 downto 0);
    signal dv_dlo  : unsigned(23 downto 0);
    signal dv_cnt0 : unsigned(4 downto 0);
    signal dv_busy, dv_rel, dv_done, dv_sat, dv_neg : std_logic;
    signal dv_q    : unsigned(23 downto 0);
    signal dv_e    : unsigned(4 downto 0);
    signal dv_claim : std_logic := '0';
    signal dcnt    : unsigned(4 downto 0) := (others => '0');
    signal dfin    : std_logic := '0';
    signal dph     : std_logic := '0';
    -- OUT / IN
    signal rg_ra   : unsigned(7 downto 0) := (others => '0');
    signal o_we    : std_logic := '0';
    signal o_idx   : unsigned(1 downto 0) := (others => '0');
    signal o_dat   : std_logic_vector(23 downto 0) := (others => '0');
    signal pidx    : unsigned(4 downto 0) := (others => '0');

    function f_hi(x : signed(23 downto 0)) return signed is
        variable v : signed(17 downto 0);
    begin
        v := x(23 downto 6);
        if x(5 downto 0) /= "000000" then v(0) := '1'; end if;
        return v;
    end function;

    function f_off(c : std_logic_vector(1 downto 0)) return unsigned is
    begin
        case c is
            when "01"   => return to_unsigned(1, 5);
            when "10"   => return to_unsigned(31, 5);
            when others => return to_unsigned(0, 5);
        end case;
    end function;

    function f_pipe_idle(v : t_vp) return boolean is
    begin
        for i in 1 to 15 loop
            if v(i) = '1' then return false; end if;
        end loop;
        return true;
    end function;
begin
    o_pidx  <= pidx;
    o_owe   <= o_we;
    o_oidx  <= o_idx;
    o_odata <= o_dat;
    o_rg_ra <= rg_ra;
    o_dbgw  <= rf_we & std_logic_vector(rf_wa) & wr_d;
    o_gend  <= gend;
    o_geo   <= geo;
    o_wait  <= waiting;
    o_dbg   <= std_logic_vector(pc) & std_logic_vector(to_unsigned(t_st'pos(st), 7));

    -- shape table and trail ring writes, straight from P1 (the caller's RAM registers them)
    p1 <= vp(2) when ex_fast = '1' else vp(3);

    o_st_we <= p1 when ex_op = OP_OUTS and ex_sc = '0' else '0';
    o_st_wa <= p1cnt & (ex_w(3 downto 0) + unsigned(ex_sv(3 downto 0))) when ex_m(2) = '1' else
               p1cnt & ex_w(3 downto 0);
    o_st_wd <= std_logic_vector(x_b(7 downto 0)) & std_logic_vector(x_a) when ex_m(0) = '1' else
               std_logic_vector(x_a(15 downto 0)) & std_logic_vector(x_b(15 downto 0));
    o_rg_we <= p1 when ex_op = OP_OUTR and ex_sc = '0' else '0';
    o_rg_wa <= p1cnt & (ex_w(2 downto 0) + unsigned(ex_sv(2 downto 0)));
    o_rg_wd <= std_logic_vector(x_a(15 downto 0)) & std_logic_vector(x_b(15 downto 0));

    ---------------------------------------------------------------------------
    -- memories (one write statement each, registered reads)
    ---------------------------------------------------------------------------
    p_umem : process(clk)
    begin
        if rising_edge(clk) then
            umem_q <= umem(to_integer(umem_ra));
            if umem_we = '1' then umem(to_integer(umem_wa)) <= x"00" & wr_d; end if;
        end if;
    end process p_umem;

    p_rf : process(clk)
    begin
        if rising_edge(clk) then
            rf_q <= rf(to_integer(rf_ra));
            if rf_we = '1' then rf(to_integer(rf_wa)) <= wr_d; end if;
        end if;
    end process p_rf;

    p_cram : process(clk)
    begin
        if rising_edge(clk) then
            cr_q <= C_BQ_CRAM(to_integer(cr_a));
        end if;
    end process p_cram;

    ---------------------------------------------------------------------------
    -- the divider core
    ---------------------------------------------------------------------------
    u_div : entity work.bouquet_vdiv
        port map (clk => clk, i_load => dv_ld, i_r0 => dv_r0, i_dlo => dv_dlo, i_aq => fe_aq,
                  i_neg => fe_neg, i_e => fe_e, i_cnt => dv_cnt0,
                  o_busy => dv_busy, o_rel => dv_rel, o_done => dv_done, o_q => dv_q, o_sat => dv_sat,
                  o_neg => dv_neg, o_e => dv_e);

    -- DIV front end, stage 4: |N| << w (w = 0, 12, 14 or 15) splits into the remainder's start (top 15 bits)
    -- and the dividend bits still to come (w = 9: |N| >> 9 and nine bits to come); saturate when the quotient
    -- would not fit (or Q = 0).  The core loads these at the end of stage 4.
    with ex_w select dv_d39 <=
        shift_left(resize(fe_an, 39), 12) when "01100",
        shift_left(resize(fe_an, 39), 14) when "01110",
        shift_left(resize(fe_an, 39), 15) when "01111" | "01001",
        resize(fe_an, 39) when others;
    dv_r0   <= dv_d39(38 downto 24);
    dv_dlo  <= dv_d39(23 downto 0);
    dv_cnt0 <= to_unsigned(8, 5) when ex_w = "01001" else to_unsigned(23, 5);

    ---------------------------------------------------------------------------
    -- sequencer
    ---------------------------------------------------------------------------
    p_seq : process(clk)
        variable v_ir  : std_logic_vector(31 downto 0);
        variable v_op  : unsigned(3 downto 0);
        variable v_sc  : std_logic;
        variable v_m   : std_logic_vector(3 downto 0);
        variable v_e   : unsigned(4 downto 0);
        variable v_bt  : boolean;
        variable v_idx : unsigned(6 downto 0);
        variable v_ta  : unsigned(5 downto 0);
        variable v_k10 : std_logic_vector(9 downto 0);
        variable v_fast : boolean;
    begin
        if rising_edge(clk) then
            vp_in <= '0';
            ex_start <= '0';
            gend  <= '0';
            o_we  <= '0';
            st_dec <= '0';
            if i_go = '1' then go_pend <= '1'; end if;
            if dv_rel = '1' then dv_claim <= '0'; end if;
            if i_lanes = '1' then e_last <= to_unsigned(23, 5); else e_last <= to_unsigned(31, 5); end if;
            if f_pipe_idle(vp) and dv_busy = '0' and dv_claim = '0' and dv_load = '0' and vp_in = '0' then
                x_rdy <= '1';
            else
                x_rdy <= '0';
            end if;

            case st is
                when S_F0 =>
                    umem_ra <= pc;
                    st <= S_F1;
                when S_F1 =>
                    st <= S_F2;
                when S_F2 =>
                    ir <= umem_q;
                    pc <= pc + 1;
                    st <= S_DEC;
                    st_dec <= '1';
                when S_DEC =>
                    null;                    -- (below the case, on st_dec)
                when S_SV1 =>
                    st <= S_SV2;
                when S_SV2 =>
                    v_ir := ir;
                    v_op := unsigned(v_ir(30 downto 27));
                    -- Sv, or the immediates of ADDI / MULI
                    if v_ir(31) = '1' and v_op = OP_IDX then
                        if v_ir(2) = '1' then
                            sv_n <= signed(resize(unsigned(v_ir(14 downto 4)) & "00000", 24));
                        else
                            sv_n <= signed(resize(unsigned(v_ir(14 downto 4)), 24));
                        end if;
                    elsif v_ir(31) = '1' and v_op = OP_MULI then
                        v_k10 := v_ir(14 downto 9) & v_ir(3 downto 0);
                        sv_n <= resize(signed(v_k10), 24);
                    else
                        sv_n <= signed(umem_q(23 downto 0));
                    end if;
                    if v_ir(31) = '1' and v_op = OP_CTL then
                        -- BR on Sv
                        case v_ir(1 downto 0) is
                            when "00"   => v_bt := umem_q(23) = '1';
                            when "01"   => v_bt := umem_q(23) = '0';
                            when "10"   => v_bt := umem_q(23 downto 0) = x"000000";
                            when others => v_bt := umem_q(23 downto 0) /= x"000000";
                        end case;
                        if v_bt then pc <= unsigned(v_ir(23 downto 15)); end if;
                        st <= S_F0;
                    else
                        st <= S_EXE; st_exe <= '1';
                    end if;

                when S_EXE =>
                    null;                    -- (below the case: the issue, on st_exe)

                when S_VLOOP =>
                    -- issue: A of element e (then B on the next clock, unless fast; MUL then waits four more)
                    v_e := ve_e;
                    if ex_fast = '1' then
                        rf_ra <= ex_a & (v_e + ex_oa);
                        rg_ra <= v_e & (ex_w(2 downto 0) + unsigned(ex_sv(2 downto 0)));
                        vp_in <= '1';
                        ve_e <= v_e + 1;
                        if v_e = e_last then st <= S_F0; end if;
                    else
                        if ph = 0 then
                            rf_ra <= ex_a & (v_e + ex_oa);
                            vp_in <= '1';
                        elsif ph = 1 then
                            rf_ra <= ex_b & (v_e + ex_ob);
                        end if;
                        if (ph = 1 and ex_mul = '0') or ph = 5 then
                            ph <= (others => '0');
                            ve_e <= v_e + 1;
                            if v_e = e_last then st <= S_F0; end if;
                        else
                            ph <= ph + 1;
                        end if;
                    end if;

                when S_DLOOP =>
                    -- DIV: the next element once the divider is (nearly) free
                    if dph = '0' then
                        if dfin = '1' then
                            st <= S_F0;
                        elsif dv_claim = '0' then
                            dv_claim <= '1';
                            rf_ra <= ex_a & dcnt;
                            vp_in <= '1';
                            dph <= '1';
                        end if;
                    else
                        rf_ra <= ex_b & dcnt;
                        if dcnt = e_last then dfin <= '1'; end if;
                        dcnt <= dcnt + 1;
                        dph <= '0';
                    end if;

                when S_SCB =>
                    umem_ra <= "111" & ex_d;
                    st <= S_SCW;
                when S_SCW =>
                    -- the scalar result is written by the pipeline (or the divider)
                    if f_pipe_idle(vp) and vp_in = '0' and dv_busy = '0' and dv_load = '0' and dv_done = '0' then
                        st <= S_F0;
                    end if;

                when S_TAB1 => st <= S_TAB2;
                when S_TAB2 => st <= S_TAB3;
                when S_TAB3 =>
                    -- idx = (A >> w) & 127 (w = 0, 5 or 11), registered; the table word 400 + ((s + idx / 2) & 63)
                    -- is addressed a clock later (S_TABA)
                    case ex_w is
                        when "00101" => v_idx := unsigned(umem_q(11 downto 5));
                        when "01011" => v_idx := unsigned(umem_q(17 downto 11));
                        when others  => v_idx := unsigned(umem_q(6 downto 0));
                    end case;
                    tab_idx <= v_idx;
                    st <= S_TABA;
                when S_TABA =>
                    v_ta := unsigned(ir(14 downto 9)) + resize(tab_idx(6 downto 1), 6);
                    umem_ra <= to_unsigned(400, 9) + resize(v_ta, 9);
                    tsel <= tab_idx(0);
                    st <= S_TAB4;
                when S_TAB4 =>
                    tdone <= '1';
                    if tdone = '1' then
                        tdone <= '0';
                        st <= S_F0;
                    end if;

                when S_IN1 => st <= S_IN2;
                when S_IN2 => st <= S_IN3;
                when S_IN3 => st <= S_F0;

                when S_OUT1 => st <= S_OUT2;
                when S_OUT2 => st <= S_OUT3;
                when S_OUT3 =>
                    o_dat <= umem_q(23 downto 0);
                    o_idx <= ex_w(1 downto 0);
                    o_we  <= '1';
                    st <= S_F0;

                when S_WAIT =>
                    if go_pend = '1' then
                        go_pend <= '0';
                        waiting <= '0';
                        geo <= '1';
                        st <= S_F0;
                    end if;
            end case;
            if st_dec = '1' then
                -- decode (one clock): control flow, or on to the scalar read
                v_ir := ir;
                v_op := unsigned(v_ir(30 downto 27));
                v_sc := v_ir(31);
                umem_ra <= "111" & unsigned(v_ir(14 downto 9));
                pidx <= unsigned(v_ir(8 downto 4));
                if v_sc = '1' and v_op = OP_CTL then
                    case v_ir(26 downto 24) is
                        when "000" => pc <= unsigned(v_ir(23 downto 15)); st <= S_F0;           -- JMP
                        when "001" => lr <= pc; pc <= unsigned(v_ir(23 downto 15)); st <= S_F0; -- CALL
                        when "010" => pc <= lr; st <= S_F0;                                    -- RET
                        when "011" => st <= S_SV1;                                             -- BR
                        when others => st <= S_EXE; st_exe <= '1';                             -- WAIT, GEND
                    end case;
                else
                    st <= S_SV1;
                end if;
            end if;
            if st_exe = '1' then

                -- start the instruction once the one before has drained
                v_ir := ir;
                v_op := unsigned(v_ir(30 downto 27));
                v_sc := v_ir(31);
                v_m  := v_ir(3 downto 0);
                if v_sc = '1' and v_op = OP_IDX then v_m := "00" & v_ir(1) & '1'; end if;   -- ADDI: QS, NQ
                if v_sc = '1' and v_op = OP_MULI then v_m := "0001"; end if;               -- MULI: QS
                -- (x_rdy: nothing issues while S_EXE waits, so a drained pipe stays drained)
                if x_rdy = '1' then
                    st_exe <= '0';
                    w_t <= '0'; w_flt <= '0'; w_s1 <= '0'; w_sin <= '0'; w_tb <= '0'; w_tw <= '0';
                    w_mul <= '0'; w_dv <= '0'; w_in <= '0'; w_ts <= '0';
                    if v_op = OP_ADD or (v_sc = '1' and v_op = OP_IDX) then w_t <= '1';
                    elsif v_op = OP_FLT then w_flt <= '1';
                    elsif v_op = OP_MNX or v_op = OP_CSG or v_op = OP_INR or v_op = OP_IDX then w_s1 <= '1';
                    elsif v_op = OP_SIN then w_sin <= '1';
                    elsif v_op = OP_TAB and v_sc = '0' then
                        if v_m(2) = '1' then w_tb <= '1'; else w_tw <= '1'; end if;
                    elsif v_op = OP_MUL or v_op = OP_MULI then w_mul <= '1';
                    elsif v_op = OP_DIV then w_dv <= '1';
                    elsif v_op = OP_IN then w_in <= '1';
                    elsif v_op = OP_TAB then w_ts <= '1';
                    end if;
                    ex_sc <= v_sc;
                    ex_op <= v_op;
                    ex_w  <= unsigned(v_ir(8 downto 4));
                    ex_m  <= v_m;
                    ex_sv <= sv_n;
                    if v_ir(8 downto 4) /= "00000" then ex_rb <= '1'; else ex_rb <= '0'; end if;
                    if v_op = OP_ADD or (v_sc = '1' and v_op = OP_IDX) then
                        ex_cls <= '1';
                    else
                        ex_cls <= '0';
                    end if;
                    ex_tb <= shift_left(resize(unsigned(v_ir(14 downto 9)), 9), 3);
                    if v_ir(3) = '1' then
                        ex_tb <= shift_left(resize(unsigned(v_ir(14 downto 9)), 9), 3)
                                 + shift_left(resize(i_pal, 9), 4);
                    end if;
                    ex_oa <= (others => '0'); ex_ob <= (others => '0');
                    if v_op = OP_ADD then
                        ex_oa <= f_off(v_ir(5 downto 4)); ex_ob <= f_off(v_ir(7 downto 6));
                    elsif v_op = OP_OUTS and v_ir(1) = '1' then
                        ex_oa <= to_unsigned(1, 5); ex_ob <= to_unsigned(1, 5);
                    end if;
                    -- one element a clock when no B operand is read
                    case v_op is
                        when OP_ADD | OP_MNX => v_fast := v_m(0) = '1';
                        when OP_CSG          => v_fast := v_m(0) = '0';
                        when OP_FLT | OP_SIN | OP_TAB | OP_IDX | OP_INR => v_fast := true;
                        when others          => v_fast := false;
                    end case;
                    if v_fast then ex_fast <= '1'; else ex_fast <= '0'; end if;
                    if v_op = OP_MUL then ex_mul <= '1'; else ex_mul <= '0'; end if;
                    ve_e <= (others => '0');
                    ph   <= (others => '0');
                    dcnt <= (others => '0');
                    dfin <= '0';
                    dph  <= '0';
                    ex_start <= '1';
                    if v_sc = '1' then
                        ex_d <= unsigned(v_ir(26 downto 21));
                        if v_op = OP_CTL then
                            if v_ir(26 downto 24) = "100" then          -- WAIT
                                waiting <= '1';
                                geo <= '0';
                                st <= S_WAIT;
                            else                                         -- GEND
                                gend <= '1';
                                geo <= '0';
                                st <= S_F0;
                            end if;
                        elsif v_op = OP_IN then
                            st <= S_IN1;
                        else
                            -- A (then B) from the scalar store
                            umem_ra <= "111" & unsigned(v_ir(20 downto 15));
                            if v_op = OP_TAB then
                                st <= S_TAB1;
                            elsif v_op = OP_OUT then
                                st <= S_OUT1;
                            else
                                vp_in <= '1';
                                st <= S_SCB;
                            end if;
                        end if;
                    else
                        ex_d <= resize(unsigned(v_ir(26 downto 23)), 6);
                        ex_a <= unsigned(v_ir(22 downto 19));
                        ex_b <= unsigned(v_ir(18 downto 15));
                        if v_op = OP_DIV then
                            st <= S_DLOOP;
                        else
                            st <= S_VLOOP;
                        end if;
                    end if;
                end if;
            end if;
            if i_rst = '1' then
                pc <= (others => '0'); st <= S_F0; st_exe <= '0'; st_dec <= '0'; geo <= '0'; waiting <= '0';
                dv_claim <= '0';
                go_pend <= '0';
            end if;
        end if;
    end process p_seq;

    ---------------------------------------------------------------------------
    -- pipeline: operands, units, the write register
    ---------------------------------------------------------------------------
    p_pipe : process(clk)
        variable v_q    : signed(23 downto 0);
        variable v_q2   : signed(23 downto 0);
        variable v_lt   : boolean;
        variable v_c    : signed(23 downto 0);
        variable v_u    : std_logic_vector(22 downto 0);
        variable v_fe   : unsigned(3 downto 0);
        variable v_q4   : unsigned(1 downto 0);
        variable v_i    : unsigned(7 downto 0);
        variable v_sh   : unsigned(8 downto 0);
        variable v_g3   : std_logic_vector(2 downto 0);
        variable v_t8   : signed(20 downto 0);
        variable v_hi   : signed(18 downto 0);
        variable v_tt   : signed(21 downto 0);
        variable v_fb   : signed(17 downto 0);
        variable v_mfa  : signed(17 downto 0);
        variable v_mfa3 : unsigned(18 downto 0);
        variable v_mbp, v_mneg : std_logic;
        variable v_mt   : std_logic_vector(2 downto 0);
        variable v_mtc  : signed(22 downto 0);
        variable v_x26  : signed(25 downto 0);
        variable v_m26  : signed(25 downto 0);
        variable v_g    : signed(37 downto 0);
        variable v_gs   : signed(37 downto 0);
        variable v_s25  : signed(24 downto 0);
        variable v_dn, v_dq : signed(23 downto 0);
        variable v_we   : std_logic;
        variable v_pre  : std_logic_vector(23 downto 0);
        variable v_ng   : std_logic;
        variable v_vq   : unsigned(23 downto 0);
        variable v_dve  : unsigned(4 downto 0);
        variable v_isdv : boolean;
        variable v_tb   : std_logic_vector(7 downto 0);
        variable v_ts   : std_logic_vector(15 downto 0);
    begin
        if rising_edge(clk) then
            vp(1) <= vp_in;
            for i in 2 to 15 loop vp(i) <= vp(i - 1); end loop;

            -- operands (registered copies of the block-RAM words)
            if vp(1) = '1' then
                if ex_sc = '1' then x_a <= signed(umem_q(23 downto 0)); else x_a <= signed(rf_q); end if;
                if ex_m(0) = '1' then rg_h <= i_rg_q(31 downto 16); else rg_h <= i_rg_q(15 downto 0); end if;
            end if;
            if vp(2) = '1' then
                if ex_sc = '1' then x_b <= signed(umem_q(23 downto 0)); else x_b <= signed(rf_q); end if;
            end if;

            dv_load <= dv_ld;
            -- the divider loads at stage 4 (ex_op holds while any element is in the pipeline)
            if p1 = '1' and ex_op = OP_DIV then dv_ld <= '1'; else dv_ld <= '0'; end if;

            -- P1 (stage 3, or 2 when fast): x_a, x_b valid
            s4 <= p1; s5 <= s4; s6 <= s5;
            if ex_start = '1' then p1cnt <= (others => '0'); end if;
            if p1 = '1' then
                p1cnt <= p1cnt + 1;
                if ex_m(0) = '1' then v_q := ex_sv; else v_q := x_b; end if;
                -- ADD: t = A +- (2) Q with the sign of Q flipped by NA; the result -t when NA (the negator at the write)
                if ex_m(2) = '1' then v_q2 := shift_left(v_q, 1); else v_q2 := v_q; end if;
                if (ex_m(1) xor ex_m(3)) = '1' then
                    r_t <= x_a - v_q2;
                else
                    r_t <= x_a + v_q2;
                end if;
                if ex_m(0) = '1' then v_c := x_b; else v_c := x_a; end if;
                if ex_op = OP_CSG then
                    r_neg <= v_c(23) and not ex_m(1);
                elsif ex_cls = '1' then
                    r_neg <= ex_m(3);
                else
                    r_neg <= '0';
                end if;
                -- MNX, CSG (zero; the negation at the write), INR, IDX
                v_lt := x_a < v_q;
                case ex_op is
                    when OP_MNX =>
                        if v_lt = (ex_m(1) = '1') then r_s1 <= v_q; else r_s1 <= x_a; end if;
                    when OP_CSG =>
                        if v_c(23) = '1' and ex_m(1) = '1' then r_s1 <= (others => '0'); else r_s1 <= x_a; end if;
                    when OP_INR =>
                        r_s1 <= resize(signed(rg_h), 24);
                    when others =>
                        r_s1 <= signed(resize(p1cnt, 24));
                end case;
                -- FLT: the exponent from the one's complement, highest set bit of bits 22..9
                v_u := std_logic_vector(x_a(22 downto 0));
                if x_a(23) = '1' then v_u := not v_u; end if;
                v_fe := (others => '0');
                for i in 9 to 22 loop
                    if v_u(i) = '1' then v_fe := to_unsigned(i - 8, 4); end if;
                end loop;
                f_e <= v_fe;
                f_x <= x_a;
                -- SIN / TAB: the constant-ROM address
                if ex_op = OP_SIN then
                    v_q4 := unsigned(x_a(23 downto 22));
                    if ex_m(0) = '1' then v_q4 := v_q4 + 1; end if;
                    v_i := unsigned(x_a(21 downto 14));
                    if v_q4(0) = '1' then v_i := not v_i; end if;
                    cr_a <= '0' & v_i;
                    s_neg(1) <= v_q4(1);
                else
                    if ex_w(3) = '1' then v_sh := unsigned(x_a(23 downto 15));
                    else v_sh := unsigned(x_a(10 downto 2)); end if;
                    cr_a <= ex_tb + v_sh;
                    s_neg(1) <= '0';
                end if;
                -- MUL operands (MULI: lo(A) x the immediate)
                if ex_m(1) = '1' and ex_op = OP_MUL then v_mfa := f_hi(x_a); else v_mfa := x_a(17 downto 0); end if;
                m_fa <= v_mfa;
                -- 3 fa = fa + 2 fa over the low 17 bits, the sign put back on top (no sign net on both inputs of
                -- a carry): (u + 2 (u - 2^17 s)) - 2^19 s = 3 (u - 2^18 s)
                v_mfa3 := ('0' & unsigned(v_mfa)) + ('0' & unsigned(v_mfa(16 downto 0)) & '0');
                m_fa3 <= signed(v_mfa(17) & std_logic_vector(v_mfa3));
                if ex_m(2) = '1' and ex_op = OP_MUL then v_fb := f_hi(v_q); else v_fb := v_q(17 downto 0); end if;
                m_fb <= std_logic_vector(v_fb);
                if ex_m(3) = '1' and ex_op = OP_MUL then
                    if ex_m(0) = '1' then m_acc0 <= x_b; else m_acc0 <= x_a; end if;
                else
                    m_acc0 <= (others => '0');
                end if;
                -- DIV front end: |N|, |Q|, the sign (scalars use divider 0)
                if ex_m(1) = '1' then v_dn := ex_sv; else v_dn := x_a; end if;
                if ex_m(0) = '1' then v_dq := ex_sv; else v_dq := x_b; end if;
                if v_dn(23) = '1' then fe_an <= unsigned(-v_dn); else fe_an <= unsigned(v_dn); end if;
                if v_dq(23) = '1' then fe_aq <= unsigned(-v_dq); else fe_aq <= unsigned(v_dq); end if;
                fe_neg <= v_dn(23) xor v_dq(23);
                fe_e <= p1cnt;
            end if;

            -- constant ROM: word at 5, fabric at 6; the sign follows
            cr_f <= cr_q;
            s_neg(2) <= s_neg(1); s_neg(3) <= s_neg(2);

            -- multiplier: a radix-8 Booth digit of fb a clock, lowest first (stages 4 .. 9):
            -- d = -4 b2 + 2 b1 + b0 + (the last digit's b2), |d| fa picked from {0, fa, 2 fa, 3 fa, 4 fa}, a negative
            -- digit as its one's complement + the carry in: the running high part + d fa in ONE adder a clock, its
            -- low three bits shifted out into m_lo (the same exact product as three bits a clock); the product
            -- shifted by w at 10, + the accumulator (and the rounding) at 11
            v_g3 := m_fb(2 downto 0);
            if vp(4) = '1' then v_mbp := '0'; else v_mbp := m_bp; end if;
            m_bp <= v_g3(2);
            v_mneg := v_g3(2);
            v_mt := v_g3(1 downto 0) & v_mbp;
            if v_mneg = '1' then v_mt := not v_mt; end if;
            v_t8 := (others => '0');
            if v_mt = "001" or v_mt = "010" then v_t8 := v_t8 or resize(m_fa, 21); end if;
            if v_mt = "011" or v_mt = "100" then v_t8 := v_t8 or shift_left(resize(m_fa, 21), 1); end if;
            if v_mt = "101" or v_mt = "110" then v_t8 := v_t8 or resize(m_fa3, 21); end if;
            if v_mt = "111" then v_t8 := v_t8 or shift_left(resize(m_fa, 21), 2); end if;
            if v_mneg = '1' then v_t8 := not v_t8; end if;
            if vp(4) = '1' then v_hi := (others => '0'); else v_hi := m_hi; end if;
            v_mtc := (resize(v_hi, 22) & '1') + (resize(v_t8, 22) & v_mneg);
            v_tt := v_mtc(22 downto 1);
            m_lo <= std_logic_vector(v_tt(2 downto 0)) & m_lo(17 downto 3);
            m_hi <= v_tt(21 downto 3);
            if p1 = '0' then m_fb <= "000" & m_fb(17 downto 3); end if;
            -- q = (2 P) >> w (mod 2^25); result = (q + 2 acc + (w /= 0)) / 2 = rnd(P, w) + acc
            v_g  := m_hi & signed(m_lo) & '0';
            v_gs := shift_right(v_g, to_integer(ex_w(3 downto 0)));
            m_q  <= v_gs(24 downto 0);
            v_s25 := m_q + (m_acc1 & ex_rb);
            m_sum <= v_s25(24 downto 1);
            if vp(9) = '1' then m_acc1 <= m_acc0; end if;

            -- the write register: one source a clock (one-hot selects, AND-OR), through one conditional negator
            v_isdv := w_dv = '1';
            if w_dv = '1' then v_dve := dv_e; else v_dve := wcnt; end if;
            v_x26 := f_x & "00";
            v_m26 := shift_right(v_x26, to_integer(f_e));
            if i_light = '1' then v_tb := cr_f(15 downto 8); else v_tb := cr_f(7 downto 0); end if;
            if tsel = '1' then v_ts := umem_q(31 downto 16); else v_ts := umem_q(15 downto 0); end if;
            v_vq := dv_q;
            if dv_sat = '1' or v_vq(23) = '1' then v_vq := x"7FFFFF"; end if;
            v_pre := (std_logic_vector(r_t) and (23 downto 0 => w_t))
                  or ((x"00" & std_logic_vector(f_e) & std_logic_vector(v_m26(11 downto 0))) and (23 downto 0 => w_flt))
                  or (std_logic_vector(r_s1) and (23 downto 0 => w_s1))
                  or (std_logic_vector(resize(signed(cr_f), 24)) and (23 downto 0 => w_sin))
                  or ((x"0000" & v_tb) and (23 downto 0 => w_tb))
                  or ((x"00" & cr_f) and (23 downto 0 => w_tw))
                  or (std_logic_vector(m_sum) and (23 downto 0 => w_mul))
                  or (std_logic_vector(v_vq) and (23 downto 0 => w_dv))
                  or (i_pdata and (23 downto 0 => w_in))
                  or ((x"00" & v_ts) and (23 downto 0 => w_ts));
            v_ng := (r_neg and (w_t or w_s1)) or (s_neg(3) and w_sin) or (dv_neg and w_dv);
            v_we := ((w_t or w_flt or w_s1) and s4) or ((w_sin or w_tb or w_tw) and s6) or (w_mul and vp(12))
                    or (w_dv and dv_done);
            if w_in = '1' and st = S_IN3 then v_we := '1'; end if;
            if w_ts = '1' and st = S_TAB4 and tdone = '1' then v_we := '1'; end if;
            if v_ng = '1' then
                v_pre := std_logic_vector(unsigned(not v_pre) + 1);
            end if;

            rf_we <= '0';
            umem_we <= '0';
            if ex_start = '1' then wcnt <= (others => '0'); end if;
            if v_we = '1' then
                wr_d <= v_pre;
                if not v_isdv then wcnt <= wcnt + 1; end if;
                if ex_sc = '1' then
                    umem_we <= '1'; umem_wa <= "111" & ex_d;
                else
                    rf_we <= '1'; rf_wa <= ex_d(3 downto 0) & v_dve;
                end if;
            end if;
        end if;
    end process p_pipe;
end architecture rtl;
