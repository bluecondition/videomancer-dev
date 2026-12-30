"""base38.py: the frame of VHDL around a pipeline (pipe.py) and a program for the little processor (cpu38.py), and the pipeline pieces the putty programs share."""
from pipe import *

LIB = """library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;
"""

FRAME_D = """
    -- timing class: 0 = 1080p, 1 = 1080i, 2 = 720p, 3 = 480p, 4 = 480i, 5 = 576p, 6 = 576i; length of a field in 1/40 of 1/60 s
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_cls  : unsigned(2 downto 0) := (others => '0');
    signal s_sd, s_md : std_logic := '0';
    signal s_wm1  : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_fs   : unsigned(6 downto 0) := to_unsigned(40, 7);

    -- the program's own picture window: its start keeps the parity hsync -> start that the source usually has (vote), its width is fixed
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel  : std_logic := '0';
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt  : unsigned(10 downto 0) := (others => '0');
    signal p_av   : std_logic_vector(0 to C_T) := (others => '0');      -- p_av(t): the pixel at time t of the pipeline lies in the picture
    signal p_ax   : std_logic_vector(3 to C_T) := (others => '0');      -- the same with two more pixels on either side
    signal p_axq  : std_logic := '0';

    -- input: brightness 8 bits (black = 0), colour as one stream (even pixels Cr, odd pixels Cb, signed)
    signal i1_y, i1_u, i1_v : unsigned(9 downto 0) := (others => '0');
    signal i2_y, i2_u, i2_v : unsigned(7 downto 0) := (others => '0');
    signal i3_y, i3_c : unsigned(7 downto 0) := (others => '0');
    signal i_par  : std_logic := '0';
    signal i1_s   : std_logic_vector(2 downto 0) := (others => '0');

    -- the syncs wait in block RAM
    type t_sy is array (0 to 511) of std_logic_vector(2 downto 0);
    signal r_sy   : t_sy := (others => (others => '0'));
    signal q_sy, s_syo : std_logic_vector(2 downto 0) := (others => '1');
    signal s_wp   : unsigned(8 downto 0) := (others => '0');
    signal s_rp   : unsigned(8 downto 0) := to_unsigned(512 - C_T - 1, 9);

    -- vertical blanking = no picture for 1024 clocks
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld, s_tick : std_logic := '0';
    signal s_lp   : unsigned(0 downto 0) := "0";                         -- odd line
"""

FRAME_B = """
    ---------------------------------------------------------------------------
    -- Timing class (free running)
    ---------------------------------------------------------------------------
    p_tid : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            case to_integer(unsigned(s_tid)) is
                when 0          => s_cls <= "100";
                when 4          => s_cls <= "011";
                when 8          => s_cls <= "110";
                when 12         => s_cls <= "101";
                when 5 | 6 | 14 => s_cls <= "010";
                when 1 | 2 | 10 => s_cls <= "001";
                when others     => s_cls <= "000";
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 4 | 8 | 12 => s_sd <= '1'; s_md <= '0'; s_wm1 <= to_unsigned(719, 11);
                when 5 | 6 | 14     => s_sd <= '0'; s_md <= '1'; s_wm1 <= to_unsigned(1279, 11);
                when others         => s_sd <= '0'; s_md <= '0'; s_wm1 <= to_unsigned(1919, 11);
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 2 | 4 | 6 | 10 | 14 => s_fs <= to_unsigned(40, 7);     -- 60 fields a second
                when 1 | 5 | 8 | 12          => s_fs <= to_unsigned(48, 7);     -- 50
                when 11                      => s_fs <= to_unsigned(96, 7);     -- 25
                when 3 | 9                   => s_fs <= to_unsigned(100, 7);    -- 24
                when others                  => s_fs <= to_unsigned(80, 7);     -- 30
            end case;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The picture window. It starts 3 or 4 clocks after the source's first avid of the line, whichever keeps the hsync -> start parity at the
    -- source's usual value (the encoders pair Cb / Cr by counting from hsync), and ends after the timing's width (or at hsync)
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

            if (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') then
                p_av(0) <= '1';
                g_cnt   <= (others => '0');
            elsif p_av(0) = '1' then
                g_cnt <= g_cnt + 1;
                if g_cnt = s_wm1 or g_hsr = '1' then
                    p_av(0) <= '0';
                end if;
            end if;
            p_av(1 to C_T) <= p_av(0 to C_T - 1);
            p_ax(3)        <= p_av(0) or p_av(2) or p_av(4);
            p_ax(4 to C_T) <= p_ax(3 to C_T - 1);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Input side
    ---------------------------------------------------------------------------
    p_in : process(clk)
        variable v_y : signed(8 downto 0);
    begin
        if rising_edge(clk) then
            i1_y <= unsigned(data_in.y);
            i1_u <= unsigned(data_in.u);
            i1_v <= unsigned(data_in.v);
            i1_s <= data_in.field_n & data_in.vsync_n & data_in.hsync_n;

            v_y := signed('0' & i1_y(9 downto 2)) - 16;
            if v_y < 0 then
                i2_y <= (others => '0');
            else
                i2_y <= unsigned(v_y(7 downto 0));
            end if;
            i2_u <= not i1_u(9) & i1_u(8 downto 2);
            i2_v <= not i1_v(9) & i1_v(8 downto 2);
            if g_avr = '1' then
                i_par <= '0';
            else
                i_par <= not i_par;
            end if;

            i3_y <= i2_y;
            if (i_par xor g_sel) = '0' then
                i3_c <= i2_u;
            else
                i3_c <= i2_v;
            end if;

            s_wp <= s_wp + 1;
            s_rp <= s_rp + 1;
            r_sy(to_integer(s_wp)) <= i1_s;
            q_sy  <= r_sy(to_integer(s_rp));
            s_syo <= q_sy;

            s_fld <= '0';
            if p_av(0) = '1' then
                s_nav <= (others => '0');
            elsif s_nav(10) = '0' then
                s_nav <= s_nav + 1;
                if s_nav = 1023 then
                    s_fld <= '1';
                end if;
            end if;
            p_axq  <= p_ax(C_T);
            s_tick <= p_axq and not p_ax(C_T);
            if s_fld = '1' then
                s_lp <= "0";
            elsif s_tick = '1' then
                s_lp <= not s_lp;
            end if;
        end if;
    end process;
"""

SYNC_RAM_D = """    -- the syncs wait in block RAM
    type t_sy is array (0 to 511) of std_logic_vector(2 downto 0);
    signal r_sy   : t_sy := (others => (others => '0'));
    signal q_sy, s_syo : std_logic_vector(2 downto 0) := (others => '1');
    signal s_wp   : unsigned(8 downto 0) := (others => '0');
    signal s_rp   : unsigned(8 downto 0) := to_unsigned(512 - C_T - 1, 9);
"""
SYNC_RAM_B = """            s_wp <= s_wp + 1;
            s_rp <= s_rp + 1;
            r_sy(to_integer(s_wp)) <= i1_s;
            q_sy  <= r_sy(to_integer(s_rp));
            s_syo <= q_sy;
"""
SYNC_FF_D = """    -- the syncs wait in flip-flops (block RAM is short here)
    type t_sy is array (0 to C_T + 2) of std_logic_vector(2 downto 0);
    signal r_sy   : t_sy := (others => (others => '1'));
    signal s_syo  : std_logic_vector(2 downto 0);
"""
SYNC_FF_B = """            r_sy <= i1_s & r_sy(0 to C_T + 1);
"""

CPU_D = """
    -- the processor (program below as a listing; one memory for program and numbers)
    type t_cm is array (0 to C_CM - 1) of std_logic_vector(15 downto 0);
    signal r_cm   : t_cm := (
@CM@
    );
    signal c_q    : unsigned(15 downto 0) := (others => '0');
    signal c_ra, c_pcs, c_pc, c_wa : unsigned(@CA@ downto 0) := (others => '0');
    signal c_ir   : unsigned(15 downto 0) := (others => '0');
    signal c_in, c_m : unsigned(15 downto 0) := (others => '0');
    signal c_a    : unsigned(17 downto 0) := (others => '0');
    signal c_mq   : unsigned(15 downto 0) := (others => '0');
    signal c_x    : unsigned(5 downto 0) := (others => '0');
    signal c_mc   : unsigned(2 downto 0) := (others => '0');
    signal c_on, c_ph, c_n, c_mu, c_go, c_we, c_ow, c_pend, c_take, c_ng : std_logic := '0';      -- c_on: it stands still until the first field starts
"""

CPU_B = """
    ---------------------------------------------------------------------------
    -- The processor: 16-bit numbers, 18-bit accumulator, 2 clocks an instruction (a product: 10).
    --   ph 0: fetch; the number of the instruction before arrives.  ph 1: the number's address; the instruction before is carried out
    ---------------------------------------------------------------------------
    c_go   <= '0' when c_mu = '1' and c_mc /= 0 else '1';
    c_take <= '1' when c_ir(15 downto 14) = "11" and ((c_ir(13) = '0' and c_ir(12) = '0') or (c_ir(12) = '1' and c_a(17) = '1') or (c_ir(13) = '1' and c_a(17) = '0')) else '0';
    c_pcs  <= c_ir(@CA@ downto 0) when c_take = '1' else c_pc;
    c_ng   <= c_a(15) when c_ir(14) = '1' else c_ir(13);

    p_cra : process(c_ph, c_pcs, c_q, c_x)
    begin
        if c_ph = '0' then
            c_ra <= c_pcs;
        else
            c_ra <= c_q(@CA@ downto 0);
            for i in 0 to 5 loop
                c_ra(i) <= c_q(i) or (c_q(10) and c_x(i));
            end loop;
        end if;
    end process;

    p_cmem : process(clk)
    begin
        if rising_edge(clk) then
            if c_we = '1' then
                r_cm(to_integer(c_wa)) <= std_logic_vector(c_a(15 downto 0));
            end if;
            if c_go = '1' then
                c_q <= unsigned(r_cm(to_integer(c_ra)));
            end if;
        end if;
    end process;

    p_cpu : process(clk)
        variable v_a : unsigned(18 downto 0);
        variable v_1, v_2 : unsigned(17 downto 0);
        variable v_m : unsigned(17 downto 0);
    begin
        if rising_edge(clk) then
            -- numbers from outside
            case to_integer(c_q(3 downto 0)) is
@CIN@
                when others => c_in <= (others => '0');
            end case;

            if c_go = '1' then
                c_wa <= c_ra;
            end if;
            c_we <= c_ph and c_go and c_q(15) and not c_q(14) and not c_q(13) and not c_q(11);
            c_ow <= c_ph and c_go and c_q(15) and not c_q(14) and not c_q(13) and c_q(11);

            if s_fld = '1' then
                c_on   <= '1';
                c_ph   <= '0';
                c_pc   <= (others => '0');
                c_ir   <= (others => '0');
                c_mu   <= '0';
                c_pend <= '1';
            else
                if s_tick = '1' then
                    c_pend <= '1';
                end if;
                if c_ph = '0' then
                    if c_on = '0' or (c_ir(15 downto 13) = "101" and c_pend = '0') then
                        null;                                                   -- wait
                    else
                        if c_ir(15 downto 13) = "101" then
                            c_pend <= s_tick;
                        end if;
                        c_ph <= '1';
                        c_pc <= c_pcs + 1;
                    end if;
                    if c_ir(15 downto 14) = "01" then
                        c_mu <= '1';
                        c_mc <= "111";
                    end if;
                elsif c_go = '1' then
                    c_ph <= '0';
                    c_ir <= c_q;
                    c_mu <= '0';
                end if;
                if c_mu = '1' and c_mc /= 0 then
                    c_mc <= c_mc - 1;
                end if;
            end if;

            -- the number, upside down for a subtraction (and for the product with a negative accumulator)
            if c_ph = '0' then
                if c_ir(11) = '1' and c_ir(4) = '1' then
                    c_m <= c_a(15 downto 0) xor (15 downto 0 => c_ng);          -- the accumulator itself
                elsif c_ir(11) = '1' then
                    c_m <= c_in xor (15 downto 0 => c_ng);
                else
                    c_m <= c_q xor (15 downto 0 => c_ng);
                end if;
                c_n <= c_ng;
            end if;

            -- accumulator. A product adds two rows a clock
            v_m := (17 downto 16 => c_m(15)) & c_m;
            v_a := (c_a & '1') + (v_m & c_n);
            if c_mu = '1' and c_mq(0) = '0' then
                v_1 := c_a;
            else
                v_1 := v_a(18 downto 1);
            end if;
            v_2 := v_1(17) & v_1(17 downto 1);
            if c_mq(1) = '1' then
                v_2 := v_2 + v_m;
            end if;
            if c_ph = '0' and (c_ir(15 downto 12) = "0000" or c_ir(15 downto 14) = "01") then
                c_a <= (others => '0');
            elsif c_mu = '1' then
                c_a <= v_2(17) & v_2(17 downto 1);
            elsif c_ph = '1' and c_ir(15 downto 14) = "00" then
                c_a <= v_1;
            end if;
            if c_ph = '0' then
                c_mq <= (c_a(14 downto 0) xor (14 downto 0 => c_a(15))) & '0';
            else
                c_mq <= "00" & c_mq(15 downto 2);
            end if;

            if o_x = '1' then
                c_x <= c_a(5 downto 0);
            end if;
        end if;
    end process;
"""

COPY_D = """
    -- the stored picture: 128 x 128 points of 4 bits in four banks (even / odd row, even / odd column), colour 64 x 32 points (Cr, Cb: 4 bits each) likewise
    type t_st is array (0 to 4095) of std_logic_vector(3 downto 0);
    type t_sc is array (0 to 511) of std_logic_vector(7 downto 0);
    signal r_s00, r_s01, r_s10, r_s11 : t_st := (others => (others => '0'));
    signal r_c00, r_c01, r_c10, r_c11 : t_sc := (others => (others => '0'));
    signal q_s00, q_s01, q_s10, q_s11 : std_logic_vector(3 downto 0) := (others => '0');
    signal q_c00, q_c01, q_c10, q_c11 : std_logic_vector(7 downto 0) := (others => '0');
    signal a_sr0, a_sr1, a_sc0, a_sc1 : unsigned(5 downto 0);              -- read addresses: row / 2 and column / 2 in the even and in the odd banks
    signal a_cr0, a_cr1 : unsigned(3 downto 0);
    signal a_cc0, a_cc1 : unsigned(4 downto 0);
    signal h_s, h_c : std_logic_vector(3 downto 0) := (others => '0');     -- the bank was just written where it is read: its last number is kept
    signal x_c    : std_logic := '0';                                      -- which colour of the word

    -- its writer
    type t_wb is array (0 to 255) of std_logic_vector(31 downto 0);
    signal r_wb   : t_wb := (others => (others => '0'));
    signal w_q    : std_logic_vector(31 downto 0) := (others => '0');
    signal w_rq, w_wd : unsigned(31 downto 0) := (others => '0');
    signal w_ra, w_wa : unsigned(7 downto 0) := (others => '0');
    signal w_we   : std_logic := '0';
    signal w_av, w_avq, w_odd, w_end, w_e1, w_e2, w_e3, w_e4 : std_logic := '0';
    signal w_ph   : unsigned(5 downto 0) := (others => '0');
    signal w_f    : std_logic := '1';
    signal w_col, k_col : unsigned(7 downto 0) := (others => '0');
    signal w_sy, k_y : unsigned(10 downto 0) := (others => '0');
    signal w_su, w_sv, k_c, k_u : signed(10 downto 0) := (others => '0');
    signal w_cc   : unsigned(5 downto 0) := (others => '0');
    signal w_va, w_vi : unsigned(18 downto 0) := (others => '0');
    signal w_ro   : unsigned(6 downto 0) := (others => '1');
    signal w_ln   : unsigned(3 downto 0) := (others => '0');
    signal w_cn   : unsigned(5 downto 0) := (others => '0');
    signal w_nr, w_nc, w_tl, w_tc, w_fst, w_edge : std_logic := '0';
    signal w_ls   : std_logic_vector(2 downto 0) := (others => '0');
    signal w_old  : unsigned(7 downto 0);
    signal w_c0, w_c1, w_c2 : unsigned(7 downto 0) := (others => '0');
    signal w_ud0, w_ud1, w_lr : unsigned(8 downto 0) := (others => '0');
    signal w_s4   : unsigned(9 downto 0) := (others => '0');
    signal w_dd, w_so : signed(10 downto 0) := (others => '0');
    signal w_p    : std_logic_vector(1 to 5) := (others => '0');
    signal w_pc   : unsigned(7 downto 0) := (others => '0');
    signal w_rw   : unsigned(6 downto 0) := (others => '0');
    signal w_crw  : unsigned(4 downto 0) := (others => '0');
    signal w_v4   : unsigned(3 downto 0) := (others => '0');
    signal w_vc   : signed(8 downto 0) := (others => '0');
    signal st_we, sc_we : std_logic_vector(3 downto 0) := (others => '0');
    signal st_wa  : unsigned(11 downto 0) := (others => '0');
    signal st_wd  : unsigned(3 downto 0) := (others => '0');
    signal sc_wa  : unsigned(8 downto 0) := (others => '0');
    signal sc_wd  : unsigned(7 downto 0) := (others => '0');
"""

COPY_B = """
    ---------------------------------------------------------------------------
    -- The stored picture: means of the live one. A point is 15 units wide (HD: 8 of its 15 pixels, 720p 8 of 10, SD 4 of 5.6) and 8.4 high (1 to 8 lines).
    -- Sums and the two rows before wait in block RAM; a finished row is sharpened (twice its difference from its four neighbours) and dithered to 4 bits
    ---------------------------------------------------------------------------
    w_av <= p_av(C_TW);
    with s_cls select w_vi <=
        to_unsigned(971, 19) when "001", to_unsigned(728, 19) when "010", to_unsigned(1092, 19) when "011", to_unsigned(2184, 19) when "100",
        to_unsigned(910, 19) when "101", to_unsigned(1820, 19) when "110", to_unsigned(485, 19) when others;
    with s_cls select w_old <=                                              -- the mean from the sum
        w_rq(12 downto 5) when "001" | "010", w_rq(10 downto 3) when "011" | "110", w_rq(9 downto 2) when "100", w_rq(11 downto 4) when "101",
        w_rq(13 downto 6) when others;
    w_ra <= '0' & w_col(6 downto 0) when w_end = '1' else '1' & w_cc & k_col(0);

    p_wr : process(clk)
        variable v_p, v_q : unsigned(6 downto 0);
        variable v_t  : std_logic;
        variable v_k  : unsigned(13 downto 0);
        variable v_d  : unsigned(3 downto 0);
        variable v_s  : signed(11 downto 0);
        variable v_4  : unsigned(3 downto 0);
    begin
        if rising_edge(clk) then
            -- across: which pixels count, sums of a point
            w_avq <= w_av;
            w_odd <= w_av and not w_odd;
            v_p := ('0' & w_ph) + 1;
            v_q := v_p - 15;
            if s_md = '1' then v_q := v_p - 10; end if;
            if s_sd = '1' then
                v_p := ('0' & w_ph) + 8;
                v_q := ('0' & w_ph) - 37;
            end if;
            w_end <= '0';
            if w_av = '0' then
                w_ph <= (others => '0');
                w_f  <= '1';
            elsif v_q(6) = '0' then
                w_ph  <= v_q(5 downto 0);
                w_f   <= '1';
                w_end <= '1';
            else
                w_ph <= v_p(5 downto 0);
                w_f  <= '0';
            end if;
            v_t := (s_sd and not w_ph(5)) or (s_md and not w_ph(3)) or (not s_sd and not s_md and not w_ph(1));
            if w_av = '1' then
                if w_f = '1' then
                    w_sy <= "000" & n_x_wy;
                elsif v_t = '1' then
                    w_sy <= w_sy + n_x_wy;
                end if;
                if v_t = '1' then
                    if w_odd = '0' then w_su <= w_su + signed(n_x_wc); else w_sv <= w_sv + signed(n_x_wc); end if;
                end if;
            end if;
            if w_end = '1' and w_col(0) = '1' then                            -- (a colour point is two points wide)
                if w_av = '1' and w_odd = '0' then w_su <= resize(signed(n_x_wc), 11); else w_su <= (others => '0'); end if;
                if w_av = '1' and w_odd = '1' then w_sv <= resize(signed(n_x_wc), 11); else w_sv <= (others => '0'); end if;
            end if;

            -- down: rows of 8.4 units, colour rows of 33.75
            w_ls <= w_ls(1 downto 0) & (w_av and not w_avq);
            if s_fld = '1' then
                w_fst <= '1';
            end if;
            if w_ls(0) = '1' then
                w_fst <= '0';
                if w_fst = '1' then w_va <= (others => '0'); w_ro <= (others => '1'); else w_va <= w_va + w_vi; end if;
            end if;
            if w_ls(1) = '1' then
                w_ro <= w_va(18 downto 12);
                if w_va(12) /= w_ro(0) then w_nr <= '1'; w_ln <= (others => '0'); else w_nr <= '0'; w_ln <= w_ln + 1; end if;
                if w_va(14) /= w_ro(2) then w_nc <= '1'; w_cn <= (others => '0'); else w_nc <= '0'; w_cn <= w_cn + 1; end if;
            end if;
            case to_integer(s_cls) is
                when 1 | 2 | 5 => w_tl <= not w_ln(2); w_tc <= not (w_cn(4) or w_cn(1) or w_cn(0));
                when 3 | 6     => w_tl <= not w_ln(1); w_tc <= not (w_cn(3) or w_cn(1) or w_cn(0));
                when 4         => w_tl <= not w_ln(0); w_tc <= not (w_cn(2) or w_cn(1) or w_cn(0));
                when others    => w_tl <= not w_ln(3); w_tc <= not (w_cn(5) or w_cn(1) or w_cn(0));
            end case;
            w_rw  <= (w_ro(6 downto 1) - 1) & w_ro(0);
            w_crw <= w_ro(6 downto 2) - 1;

            -- a point is complete: its sum joins the column's (one clock later its colour: Cb with odd columns, Cr with the even one after)
            if w_av = '1' and w_avq = '0' then
                w_col <= (others => '0');
            elsif w_end = '1' then
                w_col <= w_col + 1;
            elsif p_av(C_TW + 8) = '1' and p_av(C_TW + 7) = '0' then
                w_end <= '1';                                                 -- one more after the line, for the last column
            end if;
            if w_end = '1' then
                k_y   <= w_sy;
                k_col <= w_col;
                if w_col(0) = '1' then
                    k_c  <= w_sv;
                    k_u  <= w_su;
                    w_cc <= w_col(6 downto 1);
                else
                    k_c  <= k_u;
                end if;
            end if;
            w_e1 <= w_end;
            w_e2 <= w_e1;
            w_e3 <= w_e2;
            w_e4 <= w_e3;
            w_rq <= unsigned(w_q);
            if w_e2 = '1' then v_k := "000" & k_y; else v_k := unsigned(resize(k_c, 14)); end if;
            if (w_e2 = '1' and w_nr = '1') or (w_e2 = '0' and w_nc = '1') then
                w_wd(13 downto 0) <= v_k;
            else
                w_wd(13 downto 0) <= w_rq(13 downto 0) + v_k;
            end if;
            if w_nr = '1' then
                w_wd(31 downto 16) <= w_rq(23 downto 16) & w_old;
            else
                w_wd(31 downto 16) <= w_rq(31 downto 16);
            end if;
            w_we <= '0';
            if w_e2 = '1' then
                w_wa <= '0' & k_col(6 downto 0);
                w_we <= w_tl and not k_col(7);
            else
                w_wa <= '1' & w_cc & k_col(0);
                if w_e3 = '1' and k_col /= 0 then w_we <= w_tc; end if;
            end if;

            -- sharpening: the row two above the one that starts now, one column behind
            w_p <= (w_e2 and w_nr) & w_p(1 to 4);
            if w_e2 = '1' then
                w_c0  <= w_rq(23 downto 16);
                w_c1  <= w_c0;
                w_c2  <= w_c1;
                w_ud0 <= ('0' & w_rq(31 downto 24)) + w_old;
                w_ud1 <= w_ud0;
                w_pc  <= k_col - 1;
                if k_col = 1 or k_col(7) = '1' or w_ro = 1 or w_ro = 2 then w_edge <= '1'; else w_edge <= '0'; end if;
            end if;
            w_lr <= ('0' & w_c0) + w_c2;
            w_s4 <= ('0' & w_ud1) + w_lr;
            w_dd <= signed('0' & w_c1 & "00") - signed('0' & w_s4);
            if w_edge = '1' then
                w_so <= signed("000" & w_c1);
            else
                w_so <= signed("000" & w_c1) + shift_right(w_dd, 1);
            end if;
            v_d := (w_pc(0) xor w_rw(0)) & w_rw(0) & "10";
            v_s := resize(w_so, 12) + signed("00000000" & v_d);
            if v_s(11) = '1' then st_wd <= "0000";
            elsif v_s(10 downto 8) /= 0 then st_wd <= "1111";
            else st_wd <= unsigned(v_s(7 downto 4)); end if;
            st_wa <= w_rw(6 downto 1) & w_pc(6 downto 1);
            st_we <= (others => '0');
            if w_p(5) = '1' and w_pc(7) = '0' then
                st_we(to_integer(unsigned'(w_rw(0) & w_pc(0)))) <= '1';
            end if;

            -- colour: steps of 32 (of 1024), 16 of them
            w_vc <= resize(signed(w_old), 9) + signed'("000000" & (w_cc(0) xor w_crw(0)) & w_crw(0) & '1');
            if w_vc > 63 then v_4 := "0111"; elsif w_vc < -64 then v_4 := "1000"; else v_4 := unsigned(w_vc(6 downto 3)); end if;
            sc_we <= (others => '0');
            if w_e4 = '1' and w_nc = '1' then
                if k_col(0) = '1' then
                    w_v4 <= v_4;
                elsif k_col /= 0 then
                    sc_wd <= v_4 & w_v4;
                    sc_wa <= w_crw(4 downto 1) & w_cc(5 downto 1);
                    sc_we(to_integer(unsigned'(w_crw(0) & w_cc(0)))) <= '1';
                end if;
            end if;
        end if;
    end process;

    p_wb : process(clk)
    begin
        if rising_edge(clk) then
            if w_we = '1' then r_wb(to_integer(w_wa)) <= std_logic_vector(w_wd); end if;
            w_q <= r_wb(to_integer(w_ra));
        end if;
    end process;

    p_st : process(clk)
    begin
        if rising_edge(clk) then
            if st_we(0) = '1' then r_s00(to_integer(st_wa)) <= std_logic_vector(st_wd); end if;
            if st_we(1) = '1' then r_s01(to_integer(st_wa)) <= std_logic_vector(st_wd); end if;
            if st_we(2) = '1' then r_s10(to_integer(st_wa)) <= std_logic_vector(st_wd); end if;
            if st_we(3) = '1' then r_s11(to_integer(st_wa)) <= std_logic_vector(st_wd); end if;
            q_s00 <= r_s00(to_integer(a_sr0 & a_sc0));
            q_s01 <= r_s01(to_integer(a_sr0 & a_sc1));
            q_s10 <= r_s10(to_integer(a_sr1 & a_sc0));
            q_s11 <= r_s11(to_integer(a_sr1 & a_sc1));
            if sc_we(0) = '1' then r_c00(to_integer(sc_wa)) <= std_logic_vector(sc_wd); end if;
            if sc_we(1) = '1' then r_c01(to_integer(sc_wa)) <= std_logic_vector(sc_wd); end if;
            if sc_we(2) = '1' then r_c10(to_integer(sc_wa)) <= std_logic_vector(sc_wd); end if;
            if sc_we(3) = '1' then r_c11(to_integer(sc_wa)) <= std_logic_vector(sc_wd); end if;
            q_c00 <= r_c00(to_integer(a_cr0 & a_cc0));
            q_c01 <= r_c01(to_integer(a_cr0 & a_cc1));
            q_c10 <= r_c10(to_integer(a_cr1 & a_cc0));
            q_c11 <= r_c11(to_integer(a_cr1 & a_cc1));
        end if;
    end process;

    p_hit : process(clk)
        variable v_r0, v_r1, v_c0, v_c1 : std_logic;
    begin
        if rising_edge(clk) then
            v_r0 := '0'; v_r1 := '0'; v_c0 := '0'; v_c1 := '0';
            if a_sr0 = st_wa(11 downto 6) then v_r0 := '1'; end if;
            if a_sr1 = st_wa(11 downto 6) then v_r1 := '1'; end if;
            if a_sc0 = st_wa(5 downto 0) then v_c0 := '1'; end if;
            if a_sc1 = st_wa(5 downto 0) then v_c1 := '1'; end if;
            h_s <= (st_we(3) and v_r1 and v_c1) & (st_we(2) and v_r1 and v_c0) & (st_we(1) and v_r0 and v_c1) & (st_we(0) and v_r0 and v_c0);
            v_r0 := '0'; v_r1 := '0'; v_c0 := '0'; v_c1 := '0';
            if a_cr0 = sc_wa(8 downto 5) then v_r0 := '1'; end if;
            if a_cr1 = sc_wa(8 downto 5) then v_r1 := '1'; end if;
            if a_cc0 = sc_wa(4 downto 0) then v_c0 := '1'; end if;
            if a_cc1 = sc_wa(4 downto 0) then v_c1 := '1'; end if;
            h_c <= (sc_we(3) and v_r1 and v_c1) & (sc_we(2) and v_r1 and v_c0) & (sc_we(1) and v_r0 and v_c1) & (sc_we(0) and v_r0 and v_c0);
        end if;
    end process;
"""

TAIL_B = """
    data_out.y       <= std_logic_vector(n_oy);
    data_out.u       <= std_logic_vector(n_ou);
    data_out.v       <= std_logic_vector(n_ov);
    data_out.avid    <= p_av(C_T);
    data_out.field_n <= s_syo(2);
    data_out.vsync_n <= s_syo(1);
    data_out.hsync_n <= s_syo(0);
"""
SYNC_FF_T = "    s_syo <= r_sy(C_T + 2);\n"


# ---------------------------------------------------------------------------------------------------------------- pipeline pieces
class Base:
    """what a program's pipeline is built with. b.y, b.c: the camera; b.par: even / odd pixel (0 = Cr, 1 = Cb)"""

    def __init__(b, P, sheet_line=16):
        b.P, b.line = P, sheet_line
        b.iy = P.inp("i3_y", 8, -1)
        b.ic = P.inp("i3_c", 8, -1, signed=True)
        b.lp = P.ext("s_lp", 0, 1)
        b.live_ram = False
        b.tw = None

    @property
    def odd(b):
        """the low two bits of the pixel number: a counter of its own for every place in the pipeline that asks (4 cells instead of a long delay)"""
        return b.P.xbits(2, "xo")

    # the printed test sheet, before the camera goes over it
    def sheet(b):
        """bars of colour, dark and light, a grid of 128 units and rings. The processor sends sh (colour phase, 0..2047), sq (the rings' start: distance squared / 32), sy (the line, from the middle)"""
        P = b.P
        W = 13

        def emit(t, q):                                 # units / 2 from the middle of the picture, first pixel: -2
            return [], ["if p_ax(%d) = '1' then" % t,
                        "    if s_sd = '1' then %s <= %s + 4; elsif s_md = '1' then %s <= %s + 3; else %s <= %s + 2; end if;" % ((q,) * 6),
                        "elsif s_sd = '1' then %s <= to_unsigned(8192 - 1448, 13); else %s <= to_unsigned(8192 - 1924, 13);" % (q, q), "end if;"], []
        xc = P.gen("sx", -2048, 2047, 1, emit, W)
        b.sh = P.par("sh", 0, 2047, 0, drop=5)
        b.sy = P.par("sy", -540, 540, 0, drop=5)
        q = b.rings()
        h = (xc.q(0) + b.sh.q(0)).wrap(11)
        # hue: Cr and Cb are the same zigzag a quarter apart; brightness falls where Cb rises
        o = b.odd[0]
        zz = P.reg(cat(h[9] ^ o, h[8, 3]).flip(h[10] ^ (h[9] & o)), "s_z")            # 0 .. 127
        lz = P.reg(cat(~h[9], h[8, 3]).flip(~(h[10] ^ h[9])), "s_zl")
        bar = P.reg(xc[9], "s_bar")
        n = {16: 5, 4: 3, 8: 4}[b.line]
        gy = eq((b.sy.q(0)[6, 0] ^ 64)[6, n - 1], 0)
        grid = P.reg(eq(xc[7, n], 0) | gy, "s_g")
        ring = P.reg(q, "s_r")
        yl = lz + 72                                       # 72 .. 199
        y1 = P.reg(mux(grid, P.c(12), mux(ring, P.c(216), mux(bar, yl >> 1, yl).q(0))), "s_y")
        c0 = zz.f_(0) - 64                                 # -64 .. 63
        c1 = P.reg(mux(grid | ring, P.c(0), mux(bar, c0 >> 1, c0).q(0)), "s_c")
        return y1, c1

    def rings(b):
        """1 on a ring: a quarter of (distance squared / 131072 units), moving outwards"""
        P = b.P

        def emit(t, q):
            d = ["signal r_sq : unsigned(11 downto 0) := (others => '0');", "signal %s_d : unsigned(14 downto 0) := (others => '0');" % q]
            c = ["if o_sq = '1' then r_sq <= c_a(11 downto 0); end if;",
                 "if p_ax(%d) = '1' then" % t,
                 "    %s <= %s + f_sx(%s_d, 19);" % (q, q, q),
                 "    if s_sd = '1' then %s_d <= %s_d + 32; elsif s_md = '1' then %s_d <= %s_d + 18; else %s_d <= %s_d + 8; end if;" % ((q,) * 6),
                 "else", "    %s <= r_sq & \"0000000\";" % q,
                 "    if s_sd = '1' or s_md = '1' then %s_d <= to_unsigned(32768 - 11568, 15); else %s_d <= to_unsigned(32768 - 7692, 15); end if;" % (q, q),
                 "end if;"]
            return d, c, []
        P.ports.append("sq")
        q = P.gen("sq", 0, (1 << 19) - 1, 0, emit, 19)
        return eq(q[18, 17], 0)

    def mix(b, cam=None):
        """the camera (K6: port cam, 0..16) over the sheet -> brightness, colour"""
        P = b.P
        sy, sc = b.sheet()
        k = P.par("cam", 0, 16, 0)
        out = []
        for a, s, n in ((b.iy, sy, "y"), (b.ic, sc, "c")):
            d = P.reg(a - s, "x_d" + n)
            m = P.reg(X(P, "row", (d, k[3, 0]), d.lo * 15 if d.lo < 0 else 0, d.hi * 15, 4), "x_m" + n)
            t = P.reg(mux(k[4], d.up(4), m).q(0), "x_t" + n)
            e = s + t
            lo, hi = (0, 255) if n == "y" else (-128, 127)
            out.append(P.reg(X(P, "bits", (e, 7, 0), lo, hi, 0), "x_w" + n))
        b.wy, b.wc = out
        P.same.append((out[0].a[0], out[1].a[0], 0))
        return out

    # ---- the stored picture, read at (u, v) in points (0 = the middle of the first one); the picture repeats, mirrored when fold is set
    def copy(b, u, v, fold=True, blur=True, uc=None, vc=None):
        """uc, vc: another place for the colour"""
        P = b.P
        uc, vc = u if uc is None else uc, v if vc is None else vc
        s, t = b.odd[0], b.odd[1]
        if blur:
            # neighbouring pixels read a quarter point to either side, along one diagonal on even lines and the other on odd ones: the output's [1 2 1] then hides the dither
            sv = s ^ b.lp
            uu = P.reg(u.q(4).add(mux(s, P.k(3, 4), P.k(-4, 4)), s), "c_u")
            vv = P.reg(v.q(4).add(mux(sv, P.k(3, 4), P.k(-4, 4)), sv), "c_v")
            tv = t ^ b.lp
            cu = P.reg((uc.q(3) >> 1).add(mux(t, P.k(-1, 4), P.k(-8, 4)), t), "c_cu")          # (u - 1/2) / 2 +- 1/4
            cv = P.reg((vc.q(2) >> 2).add(mux(tv, P.k(-3, 4), P.k(-10, 4)), tv), "c_cv")       # (v - 3/2) / 4 +- 1/4
        else:
            uu, vv = P.reg(u.q(4), "c_u"), P.reg(v.q(4), "c_v")
            cu, cv = P.reg((uc.q(3) >> 1) - P.k(4, 4), "c_cu"), P.reg((vc.q(2) >> 2) - P.k(6, 4), "c_cv")

        def axis(x, n, nm):
            """place x (4 fraction bits), n bits of points: addresses in the even and in the odd bank, fraction towards the odd one"""
            z = x.wrap(n + 1)
            i0, a, m = z[4], z[n + 3, 5], (z[n + 4] if fold else P.c(0))
            bb = (a + i0).wrap(n - 1).u()
            e = P.reg(mux(m, ~a, bb), "c_%se" % nm)
            o = P.reg(mux(m, ~bb, a), "c_%so" % nm)
            sw = i0 ^ m
            last = eq(z[n + 3, 4], (1 << n) - 1) if fold else P.c(0)
            f = mux(last, P.c(0), z[3, 0]).u()
            f = P.reg(cat(f.flip(sw), P.c(1)), "c_%sf" % nm).f_(5)
            return e, o, f
        r0, r1, fv = axis(vv, 7, "v")
        c0, c1, fu = axis(uu, 7, "u")
        k0, k1, gv = axis(cv, 5, "q")
        l0, l1, gu = axis(cu, 6, "p")
        q = [[P.cells("st%d%d" % (i, j), "unsigned(q_s%d%d)" % (i, j), {"a_sr%d" % i: (r0, r1)[i], "a_sc%d" % j: (c0, c1)[j]}, 4, hold="h_s(%d)" % (2 * i + j)) for j in (0, 1)] for i in (0, 1)]
        y = b._mix4(q, fu, fv, "y")
        o = b.odd[0]
        q = [[P.cells("sc%d%d" % (i, j), ("unsigned(q_c%d%d(3 downto 0))" % (i, j), "unsigned(q_c%d%d(7 downto 4))" % (i, j)), {"a_cr%d" % i: (k0, k1)[i], "a_cc%d" % j: (l0, l1)[j]}, 4, signed=True, hold="h_c(%d)" % (2 * i + j),
                      sel=o) for j in (0, 1)] for i in (0, 1)]
        c = b._mix4(q, gu, gv, "c")
        return y, c

    def _mix4(b, q, fu, fv, nm):
        """between four points on straight lines -> brightness 0 .. 255 or colour -64 .. 63.5"""
        P, c = b.P, nm == "c"
        h = []
        for i in (0, 1):
            d = P.reg(q[i][1] - q[i][0], "l_%sd%d" % (nm, i))
            m = P.reg(X(P, "row", (d, fu), d.lo * 31, d.hi * 31, 5).q(4), "l_%sm%d" % (nm, i))
            e = q[i][0] + m
            h.append(P.reg(X(P, "bits", (e, 7, 0), -128 if c else 0, 127 if c else 255, 4), "l_%sh%d" % (nm, i)))
        d = P.reg(h[1] - h[0], "l_%se" % nm)
        m = P.mul(d, fv, "l_%sg" % nm, f=4, rows=3)
        e = h[0] + m
        return P.reg(X(P, "bits", (e, 7, 0), -128 if c else 0, 127 if c else 255, 4), "l_" + nm).f_(1 if c else 0)

    def across(b, name="xx"):
        """units from the middle of the picture, in halves: a counter (12 bits), first pixel -2"""
        def emit(t, q):
            return [], ["if p_ax(%d) = '1' then" % t, "    if s_sd = '1' then %s <= %s + 4; elsif s_md = '1' then %s <= %s + 3; else %s <= %s + 2; end if;" % ((q,) * 6),
                        "elsif s_sd = '1' then %s <= to_unsigned(4096 - 1448, 12); else %s <= to_unsigned(4096 - 1924, 12);" % (q, q), "end if;"], []
        return b.P.gen(name, -1924, 1925, 1, emit, 12)

    # ---- a number carried from the line above
    def above(b, name, w, f=0):
        """what the pipeline found for the same pixel on the line above, unsigned, w bits (f of them a fraction): kept for every 16th pixel, straight lines in between (one block RAM).
        -> (the number, a function that takes what is found on this line and closes the loop). The first line of a field takes over from the first line of the field before"""
        P, r = b.P, "r_" + name

        def emit(t, q):
            v = dict(r=r, n=name, h=w - 1, t=t, e=t - 5, q=q, x=w + 3, w4=w + 4, w1=w)
            d = ["type t_%(n)s is array (0 to 255) of std_logic_vector(15 downto 0);", "signal %(r)s : t_%(n)s := (others => (others => '0'));", "attribute no_rw_check of %(r)s : signal is true;",
                 "signal %(r)s_q, %(r)s_m : unsigned(15 downto 0) := (others => '0');", "signal %(r)s_a : unsigned(6 downto 0) := (others => '0');", "signal %(r)s_c : unsigned(3 downto 0) := (others => '0');",
                 "signal %(r)s_x : unsigned(%(x)d downto 0) := (others => '0');", "signal %(r)s_v : unsigned(%(x)d downto 0);", "signal %(r)s_s : unsigned(%(w1)d downto 0) := (others => '0');", "signal %(r)s_0, %(r)s_1, %(r)s_t : std_logic := '1';      -- first / second line of the field"]
            c = ["if s_fld = '1' then %(r)s_0 <= '1'; %(r)s_1 <= '0'; elsif s_tick = '1' then %(r)s_1 <= %(r)s_0; %(r)s_0 <= '0'; end if;",
                 "%(r)s_t <= %(r)s_0 or %(r)s_1;",
                 "%(r)s_q <= unsigned(%(r)s(to_integer(%(r)s_t & %(r)s_a)));", "%(r)s_m <= %(r)s_q;",
                 "if p_ax(%(e)d) = '0' then %(r)s_a <= \"0000000\"; elsif p_ax(%(t)d) = '0' then %(r)s_a <= \"0000001\"; elsif %(r)s_c = 2 then %(r)s_a <= %(r)s_a + 1; end if;",
                 "if p_ax(%(t)d) = '1' then %(r)s_c <= %(r)s_c + 1; else %(r)s_c <= \"1110\"; end if;",
                 "if p_ax(%(t)d) = '1' then %(r)s_x <= %(r)s_v; elsif p_ax(%(e)d) = '0' then %(r)s_x <= %(r)s_m(%(h)d downto 0) & \"0000\"; end if;",
                 "if p_ax(%(t)d) = '0' then %(r)s_s <= (others => '0'); elsif %(r)s_c = 0 then %(r)s_s <= (\"0\" & %(r)s_m(%(h)d downto 0)) - (\"0\" & %(r)s_v(%(x)d downto 4)); end if;"]
            return [z % v for z in d], [z % v for z in c], ["%(r)s_v <= %(r)s_x + f_sx(%(r)s_s, %(w4)d);" % v, "%(q)s <= %(r)s_x(%(x)d downto 4);" % v]
        x = P.gen(name, 0, (1 << w) - 1, f, emit, w)
        x.a[0].tmin = 8

        def found(y):
            assert not y.s and y.w <= w, ("above", y.w, w)

            def emit(t, q, z="z"):
                v = dict(r=r, t=t - 1, z=z)
                return ["signal %(r)s_k : unsigned(3 downto 0) := (others => '0');" % v, "signal %(r)s_w : unsigned(6 downto 0) := (others => '0');" % v], [
                    "if p_ax(%(t)d) = '1' then %(r)s_k <= %(r)s_k + 1; else %(r)s_k <= \"1110\"; end if;" % v,
                    "if p_ax(%(t)d) = '0' then %(r)s_w <= (others => '0'); elsif %(r)s_k = 0 then %(r)s_w <= %(r)s_w + 1; end if;" % v,
                    "if %(r)s_k = 0 then %(r)s(to_integer(%(r)s_0 & %(r)s_w)) <= std_logic_vector(f_zx(%(z)s, 16)); end if;" % v], []
            P.gen(name + "_w", 0, 1, 0, emit, 1, dict(z=y))
        return x, found

    # ---- the live picture at any time of the pipeline (block RAM ring of one line's pixels)
    def live(b):
        P = b.P
        P.live = True

        def emit(t, q):
            d = ["type t_lr is array (0 to 511) of std_logic_vector(15 downto 0);", "signal r_lr : t_lr := (others => (others => '0'));", "signal q_lr : std_logic_vector(15 downto 0) := (others => '0');",
                 "attribute no_rw_check of r_lr : signal is true;", "signal s_lw, s_lr : unsigned(8 downto 0) := (others => '0');"]
            c = ["if p_av(C_TW) = '1' then r_lr(to_integer(s_lw)) <= std_logic_vector(n_x_wy & n_x_wc); s_lw <= s_lw + 1; end if;",
                 "q_lr <= r_lr(to_integer(s_lr));", "if p_av(%d) = '1' then s_lr <= s_lr + 1; end if;" % (t - 2),
                 "if p_av(%d) = '1' or p_av(%d) = '1' then %s <= unsigned(q_lr); end if;" % (t - 3, t - 1, q)]
            return d, c, []
        x = P.gen("lv", 0, 65535, 0, emit, 16)
        P.after.append((x.a[0], b.wy.a[0], 8))
        return x[15, 8], X(P, "bits", (x, 7, 0), -128, 127, 0)

    # ---- brightness y * g + s, colour c * gc (g, gc 0 .. 1.98; s 0 .. 255)
    def shade(b, y, c, g, s=None, gc=None, n=""):
        P = b.P
        y1 = P.mul(y, g.q(6), "sh_y" + n, f=0)
        y2 = P.reg(clamp(y1 if s is None else y1 + s.q(0), 0, 255), "sh_ys" + n)
        c1 = P.mul(c.q(1), (g if gc is None else gc).q(5), "sh_c" + n, f=1)
        return y2, P.reg(clamp(c1, -64, 63.5), "sh_cs" + n)

    # ---- the end: [1 2 1] along the line, white at 13/16, colours back to pairs
    def out(b, y, c, yf=0, scale=True):
        """y: 0 .. 255, c: -128 .. 127 (registers)"""
        P = b.P
        a = P.reg(y.px(-1) + y.px(1), "z_a")
        s = P.reg(a + (y << 1), "z_s") >> 2                                  # f = 2
        s3 = P.reg((s << 1) + s, "z_3")
        s0 = P.reg(s.q(1), "z_0")
        oy = P.reg(mux(P.av, (s3 + (s0 >> 2) + 64).q(0), P.c(64)), "oy")     # 64 + y * 13 / 4
        ca = P.reg(c.px(-2) + c.px(2), "z_ca")
        cs = P.reg(((ca + (c << 1)) >> 2).q(0).wide(8), "z_c")
        odd = b.odd[0]
        cu = mux(odd, cs.px(1), cs).wide(8)
        cv = mux(odd, cs, cs.px(-1)).wide(8)
        ou = P.reg(mux(P.av, cat(~cu[7], cu[6, 0], P.k(0), P.k(0)), P.c(512)), "ou")
        ov = P.reg(mux(P.av, cat(~cv[7], cv[6, 0], P.k(0), P.k(0)), P.c(512)), "ov")
        for n in (oy, ou, ov):
            assert n.w == 10, n.w
            P.sinks.append((n.a[0], 0))
