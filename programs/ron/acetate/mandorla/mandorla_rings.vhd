-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Mandorla line engine (entity mandorla_le; the file sorts after mandorla_pkg.vhd for analysis order): the walker (every disc of every ring, one a clock, skipping whole sides that miss the
-- line) and the disc pipeline (crossing, film depth, deposits).  Kicked once a line for the NEXT row.
--
-- Rings: ring k is a regular c-gon with k discs to a side.  Group (s, q): s = 0 the even rings (k = 2, 4, ..),
-- turned +theta; s = 1 the odd rings (k = 1, 3, ..), turned -theta.  A group loads its corner vector V_q and side
-- step E_q (x px Q7, y vpx Q7) from the geometry RAM, then steps k by 2 with adds: A = k V_q, B = k V_{q+1}.
--   SIDE  one clock a ring: the side is skipped when both ends lie past the line's band (|y - row| < ry) on the
--         same side, or past the screen (|x| < hx) on the same side.
--   WALK  one clock a disc: pos = A + f E.  Only discs inside the band are emitted.  The walk ends early
--         when it leaves the band moving away.  After an emitted disc the walker idles 3 clocks, so hits come at
--         most one every 4 clocks (4 cell writes).
-- Disc pipeline (fixed latency, no stalls):
--   radius: the ring's fixed r_k (per field); hit when r > |dy|; dx = sqrt((r + |dy|)(r - |dy|)) (normalised, a
--   256-entry table with a slope nibble); x kx (px per vpx).
--   film depth: the camera grid cell under the disc's centre (64 x 32, 4 bits), about the picture's mean (Osc: a
--   sine of the ring and time) x G -> m; the film's densities x (g0 + m) / 16 and its colour moved m / 4 along
--   the ring's grade (Gel: deeper where the picture is dark; Light: brighter where it is bright).
--   out: both edges (px Q2 from the left) and the film (B G R x 5 bits).  x waits in a delay RAM.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.mandorla_pkg.all;

entity mandorla_le is
    port (
        clk     : in  std_logic;
        -- per field (held by the top for the whole field)
        i_c     : in  unsigned(3 downto 0);              -- corners 3 .. 12
        i_kn    : in  unsigned(5 downto 0);              -- last ring
        i_kk    : in  unsigned(2 downto 0);              -- K: the radius table index cap
        i_ry    : in  unsigned(11 downto 0);             -- band half-height, vpx
        i_hx    : in  unsigned(11 downto 0);             -- screen half-width + band, px
        i_hw    : in  unsigned(10 downto 0);             -- screen half-width, px
        i_rtab  : in  std_logic_vector(103 downto 0);    -- r_0 .. r_7, 13 bits each, vpx Q4
        i_fpa   : in  unsigned(10 downto 0);             -- film position a ring, Q10
        i_fpb   : in  unsigned(10 downto 0);             -- film position between the three sublattices, Q10
        i_osd   : in  unsigned(5 downto 0);              -- Osc phase a ring (64 a turn)
        i_ost   : in  unsigned(5 downto 0);              -- Osc phase, time
        i_cam   : in  std_logic;                         -- '1' camera grid, '0' Osc
        i_gain  : in  unsigned(4 downto 0);              -- K6
        i_mean  : in  unsigned(7 downto 0);              -- the grid's mean (x 16)
        i_neg   : in  std_logic;                         -- '1': deeper where the picture is dark (Gel)
        i_gb    : in  unsigned(5 downto 0);              -- the films' base depth, Q4 (16 = the palette)
        i_hd    : in  std_logic;                         -- '1': 32-px camera cells, '0': 16-px (SD)
        i_kxc   : in  unsigned(1 downto 0);              -- px per vpx: 0 = 1, 1 = 2/3, 2 = 1/2
        i_pal   : in  unsigned(2 downto 0);              -- Light & colour set
        -- per line
        i_kick  : in  std_logic;
        i_dyc   : in  signed(20 downto 0);               -- the row's y - 540, vpx Q7
        i_yrow  : in  signed(20 downto 0);               -- the row's y, vpx Q7
        -- geometry RAM (256 x 16, registered read: o_gra -> RAM -> i_grq)
        o_gra   : out unsigned(7 downto 0);
        i_grq   : in  std_logic_vector(15 downto 0);
        -- camera grid (2048 x 4: row & column), registered read
        o_cba   : out unsigned(10 downto 0);
        i_cbq   : in  std_logic_vector(3 downto 0);
        -- a hit (at most one every 4 clocks): both edges, px Q2 from the left edge; film B G R x 5
        o_dv    : out std_logic;
        o_dxl   : out signed(15 downto 0);
        o_dxr   : out signed(15 downto 0);
        o_dw    : out std_logic_vector(14 downto 0);
        o_busy  : out std_logic
    );
end entity mandorla_le;

architecture rtl of mandorla_le is

    function f_m3(a, b : unsigned(1 downto 0)) return unsigned is
        variable v : unsigned(2 downto 0);
    begin
        v := resize(a, 3) + resize(b, 3);
        if v >= 3 then v := v - 3; end if;
        return v(1 downto 0);
    end function;

    function f_t13(t : std_logic_vector(103 downto 0); i : unsigned(2 downto 0)) return unsigned is
    begin
        case to_integer(i) is
            when 0 => return unsigned(t(12 downto 0));
            when 1 => return unsigned(t(25 downto 13));
            when 2 => return unsigned(t(38 downto 26));
            when 3 => return unsigned(t(51 downto 39));
            when 4 => return unsigned(t(64 downto 52));
            when 5 => return unsigned(t(77 downto 65));
            when 6 => return unsigned(t(90 downto 78));
            when others => return unsigned(t(103 downto 91));
        end case;
    end function;

    attribute no_rw_check : boolean;

    -- walker
    type t_ws is (W_IDLE, W_CTR, W_GLD, W_SIDE, W_WALK);
    signal ws     : t_ws := W_IDLE;
    signal w_g    : unsigned(3 downto 0) := (others => '0');       -- group load clock
    signal w_s    : std_logic := '0';                              -- the sense (0 even rings, 1 odd)
    signal w_q    : unsigned(3 downto 0) := (others => '0');       -- the side
    signal w_k    : unsigned(6 downto 0) := (others => '0');       -- the ring at SIDE
    signal w_ra   : unsigned(7 downto 0) := (others => '0');
    signal g_vx, g_vy, g_ex, g_ey : signed(15 downto 0) := (others => '0');
    signal g_wx, g_wy : signed(16 downto 0) := (others => '0');    -- V + E
    signal grq_r  : signed(15 downto 0) := (others => '0');        -- the RAM word, re-registered
    signal b_y0   : signed(20 downto 0) := (others => '0');        -- -(row - centre)
    signal c_ry, c_nry, c_hx, c_nhx : signed(13 downto 0) := (others => '0');   -- the band, whole vpx / px
    -- (the band limits are whole units, so floor(v / 128) >= L <=> v >= 128 L: the tests use v(20 downto 7))
    signal a_x, a_y, b_x, b_y : signed(20 downto 0) := (others => '0');          -- A, B (y from the row)
    signal o_ax, o_ay, o_bx, o_by : signed(17 downto 0) := (others => '0');      -- the ring step
    signal w_lk   : unsigned(1 downto 0) := (others => '0');       -- label at the side's first disc
    signal w_ls, w_ld : unsigned(1 downto 0) := (others => '0');   -- label: per ring (x k), per disc
    signal w_fk   : unsigned(11 downto 0) := (others => '0');      -- film position of the ring, Q10
    signal w_ok   : unsigned(5 downto 0) := (others => '0');       -- Osc phase of the ring
    signal p_x, p_y : signed(20 downto 0) := (others => '0');
    signal p_n    : unsigned(6 downto 0) := (others => '0');
    signal p_lab  : unsigned(1 downto 0) := (others => '0');
    signal p_ri   : unsigned(2 downto 0) := (others => '0');
    signal p_fp   : unsigned(11 downto 0) := (others => '0');
    signal p_os   : unsigned(5 downto 0) := (others => '0');
    signal p_bc   : unsigned(1 downto 0) := (others => '0');       -- idle clocks after an emitted disc
    signal p_exn, p_eyn, p_exz, p_eyz : std_logic := '0';          -- E's signs (negative / zero)
    -- emitted disc
    signal e_v    : std_logic := '0';
    signal e_x, e_y : signed(20 downto 0) := (others => '0');
    signal e_ri   : unsigned(2 downto 0) := (others => '0');
    signal e_lab  : unsigned(1 downto 0) := (others => '0');
    signal e_fp   : unsigned(11 downto 0) := (others => '0');
    signal e_os   : unsigned(5 downto 0) := (others => '0');

    -- disc pipeline (dN_ = stage N)
    signal dv     : std_logic_vector(1 to 13) := (others => '0');
    signal d1_dy  : unsigned(11 downto 0) := (others => '0');      -- |dy| vpx Q2
    signal d1_r   : unsigned(10 downto 0) := (others => '0');      -- r vpx Q2
    signal d1_xq  : std_logic_vector(15 downto 0) := (others => '0');
    signal d1_fp  : signed(12 downto 0) := (others => '0');
    signal d1_osc : signed(7 downto 0) := (others => '0');
    signal cba    : unsigned(10 downto 0) := (others => '0');
    signal d2_s   : unsigned(12 downto 0) := (others => '0');
    signal d2_d   : unsigned(11 downto 0) := (others => '0');
    signal d_hit  : std_logic_vector(2 to 14) := (others => '0');
    signal d3_q0, d3_q1, d3_q2 : unsigned(16 downto 0) := (others => '0');
    signal d4_t   : unsigned(20 downto 0) := (others => '0');
    signal d4_q2  : unsigned(16 downto 0) := (others => '0');
    signal d5_a   : unsigned(25 downto 0) := (others => '0');      -- (r + dy)(r - dy), Q4
    signal d6_a   : unsigned(25 downto 0) := (others => '0');
    signal d6_j   : unsigned(3 downto 0) := (others => '0');       -- the leading pair
    type t_u4b is array (7 to 10) of unsigned(3 downto 0);
    signal d_j    : t_u4b := (others => (others => '0'));
    type t_u8b is array (7 to 9) of unsigned(7 downto 0);
    signal d_fr   : t_u8b := (others => (others => '0'));
    signal sq_a   : unsigned(7 downto 0) := (others => '0');
    signal sq_q, d9_q : std_logic_vector(15 downto 0) := (others => '0');
    signal d10_s  : unsigned(12 downto 0) := (others => '0');      -- sqrt(m), Q4
    signal d11_dx : unsigned(12 downto 0) := (others => '0');      -- vpx Q2
    signal d12_a, d12_b : unsigned(12 downto 0) := (others => '0');
    signal d13_dx : unsigned(12 downto 0) := (others => '0');      -- px Q2
    -- film side
    type t_fpa is array (2 to 5) of signed(12 downto 0);
    signal d_fp   : t_fpa := (others => (others => '0'));
    type t_s8a is array (2 to 4) of signed(7 downto 0);
    signal d_osc  : t_s8a := (others => (others => '0'));
    signal d3_l   : unsigned(3 downto 0) := (others => '0');
    signal d4_d   : signed(8 downto 0) := (others => '0');
    signal d5_m   : signed(13 downto 0) := (others => '0');
    signal d6_g   : unsigned(5 downto 0) := (others => '0');
    signal d7_g, d8_g : unsigned(5 downto 0) := (others => '0');
    signal pl_a   : unsigned(7 downto 0) := (others => '0');
    signal pl_q, d8_w : std_logic_vector(15 downto 0) := (others => '0');
    type t_wa is array (9 to 13) of std_logic_vector(14 downto 0);
    signal d_w    : t_wa := (others => (others => '0'));
    -- the x delay RAM (written at stage 1, read for stage 13)
    type t_dl is array (0 to 255) of std_logic_vector(15 downto 0);
    signal dla    : t_dl := (others => (others => '0'));
    attribute no_rw_check of dla : signal is true;
    signal dl_wp  : unsigned(7 downto 0) := (others => '0');
    signal dla_ra : unsigned(7 downto 0);
    signal dla_q  : std_logic_vector(15 downto 0) := (others => '0');
    signal d13_xq : signed(15 downto 0) := (others => '0');
    signal q_v    : std_logic := '0';
    signal q_xl, q_xr : signed(15 downto 0) := (others => '0');
    signal q_w    : std_logic_vector(14 downto 0) := (others => '0');
begin

    ---------------------------------------------------------------------------
    -- tables and the delay RAM (registered reads; one write each)
    ---------------------------------------------------------------------------
    p_tab : process(clk)
    begin
        if rising_edge(clk) then
            sq_q <= C_MD_SQRT(to_integer(sq_a));
            pl_q <= C_MD_PAL(to_integer(pl_a));
        end if;
    end process p_tab;

    dla_ra <= dl_wp - 10;
    p_dla : process(clk)
    begin
        if rising_edge(clk) then
            dla_q <= dla(to_integer(dla_ra));
            dla(to_integer(dl_wp)) <= d1_xq;
        end if;
    end process p_dla;

    ---------------------------------------------------------------------------
    -- WALKER
    ---------------------------------------------------------------------------
    p_walk : process(clk)
        variable v_yb, v_ya, v_xr, v_xl, v_acc : std_logic;
        variable v_ob, v_oa, v_or, v_ol, v_inb, v_away : std_logic;
        variable v_ls, v_ld : unsigned(1 downto 0);
        variable v_ri : unsigned(2 downto 0);
    begin
        if rising_edge(clk) then
            grq_r <= signed(i_grq);
            e_v <= '0';

            if i_kick = '1' then
                ws <= W_CTR;
                b_y0 <= -i_dyc;
                c_ry <= signed(resize(i_ry, 14));
                c_nry <= -signed(resize(i_ry, 14));
                c_hx <= signed(resize(i_hx, 14));
                c_nhx <= -signed(resize(i_hx, 14));
                w_s <= '0'; w_q <= (others => '0');
            else
                case ws is
                    when W_IDLE => null;

                    when W_CTR =>                                   -- the centre disc
                        e_v <= '1'; e_x <= (others => '0'); e_y <= b_y0;
                        e_ri <= (others => '0'); e_lab <= "01";
                        e_fp <= (others => '0'); e_os <= to_unsigned(0, 6) - i_ost;
                        w_g <= (others => '0');
                        ws <= W_GLD;

                    when W_GLD =>                                   -- load V, E; set up the group
                        w_g <= w_g + 1;
                        case to_integer(w_g) is
                            when 3 => g_vx <= grq_r;
                            when 4 => g_vy <= grq_r;
                            when 5 => g_ex <= grq_r;
                                      g_wx <= resize(g_vx, 17) + resize(grq_r, 17);
                            when 6 => g_ey <= grq_r;
                                      g_wy <= resize(g_vy, 17) + resize(grq_r, 17);
                            when others => null;
                        end case;
                        -- labels (c = 6: the triangular lattice's 3-colouring; else (m - k) mod 3)
                        if i_c = 6 then
                            if w_q(0) = '0' then v_ls := "01"; v_ld := "01"; else v_ls := "10"; v_ld := "10"; end if;
                        else
                            if w_q = 0 then v_ls := "10";
                            elsif w_q = 1 or w_q = 4 or w_q = 7 or w_q = 10 then v_ls := "00";
                            elsif w_q = 2 or w_q = 5 or w_q = 8 or w_q = 11 then v_ls := "01";
                            else v_ls := "10"; end if;
                            v_ld := "01";
                        end if;
                        if w_g = 7 then                             -- A = B = 0; the first step k0 V
                            a_x <= (others => '0'); a_y <= b_y0; b_x <= (others => '0'); b_y <= b_y0;
                            if w_s = '1' then
                                o_ax <= resize(g_vx, 18); o_ay <= resize(g_vy, 18);
                                o_bx <= resize(g_wx, 18); o_by <= resize(g_wy, 18);
                                w_lk <= v_ls;
                                w_fk <= resize(i_fpa, 12);
                                w_ok <= i_osd - i_ost;
                                w_k <= to_unsigned(1, 7);
                            else
                                o_ax <= shift_left(resize(g_vx, 18), 1); o_ay <= shift_left(resize(g_vy, 18), 1);
                                o_bx <= shift_left(resize(g_wx, 18), 1); o_by <= shift_left(resize(g_wy, 18), 1);
                                w_lk <= f_m3(v_ls, v_ls);
                                w_fk <= shift_left(resize(i_fpa, 12), 1);
                                w_ok <= shift_left(i_osd, 1) - i_ost;
                                w_k <= to_unsigned(2, 7);
                            end if;
                            w_ls <= v_ls; w_ld <= v_ld;
                            p_exn <= g_ex(15); p_eyn <= g_ey(15);
                            if g_ex = 0 then p_exz <= '1'; else p_exz <= '0'; end if;
                            if g_ey = 0 then p_eyz <= '1'; else p_eyz <= '0'; end if;
                        elsif w_g = 8 then                          -- step to the first ring; then 2 V a ring
                            a_x <= a_x + o_ax; a_y <= a_y + o_ay; b_x <= b_x + o_bx; b_y <= b_y + o_by;
                            o_ax <= shift_left(resize(g_vx, 18), 1); o_ay <= shift_left(resize(g_vy, 18), 1);
                            o_bx <= shift_left(resize(g_wx, 18), 1); o_by <= shift_left(resize(g_wy, 18), 1);
                            ws <= W_SIDE;
                        end if;

                    when W_SIDE =>
                        if a_y(20 downto 7) >= c_ry and b_y(20 downto 7) >= c_ry then v_yb := '1'; else v_yb := '0'; end if;
                        if a_y(20 downto 7) < c_nry and b_y(20 downto 7) < c_nry then v_ya := '1'; else v_ya := '0'; end if;
                        if a_x(20 downto 7) >= c_hx and b_x(20 downto 7) >= c_hx then v_xr := '1'; else v_xr := '0'; end if;
                        if a_x(20 downto 7) < c_nhx and b_x(20 downto 7) < c_nhx then v_xl := '1'; else v_xl := '0'; end if;
                        v_acc := not (v_yb or v_ya or v_xr or v_xl);
                        if w_k > i_kn then
                            w_g <= (others => '0');
                            if w_q = i_c - 1 then
                                w_q <= (others => '0');
                                if w_s = '1' then ws <= W_IDLE; else w_s <= '1'; ws <= W_GLD; end if;
                            else
                                w_q <= w_q + 1; ws <= W_GLD;
                            end if;
                        else
                            -- the walk's start loads every SIDE clock (used only once WALK is entered):
                            -- only the state follows the band test, so its cone drives few enables
                            p_x <= a_x; p_y <= a_y;
                            p_n <= w_k; p_lab <= w_lk; p_fp <= w_fk; p_os <= w_ok;
                            if w_k > i_kk then v_ri := i_kk; else v_ri := w_k(2 downto 0); end if;
                            p_ri <= v_ri;
                            if v_acc = '1' then
                                ws <= W_WALK;
                            end if;
                            a_x <= a_x + o_ax; a_y <= a_y + o_ay; b_x <= b_x + o_bx; b_y <= b_y + o_by;
                            w_k <= w_k + 2;
                            w_lk <= f_m3(w_lk, f_m3(w_ls, w_ls));
                            w_fk <= w_fk + shift_left(resize(i_fpa, 12), 1);
                            w_ok <= w_ok + shift_left(i_osd, 1);
                        end if;

                    when W_WALK =>
                        -- the emit registers copy every WALK clock (they matter only with e_v), and the walk
                        -- steps on every non-bubble clock (a step past the exit is discarded): the band test
                        -- then drives only the state, e_v and the bubble count
                        e_x <= p_x; e_y <= p_y; e_ri <= p_ri; e_lab <= p_lab; e_fp <= p_fp; e_os <= p_os;
                        if p_bc /= 0 then
                            p_bc <= p_bc - 1;
                        else
                            p_x <= p_x + g_ex; p_y <= p_y + g_ey;
                            p_lab <= f_m3(p_lab, w_ld);
                            p_n <= p_n - 1;
                            if p_y(20 downto 7) >= c_ry then v_ob := '1'; else v_ob := '0'; end if;
                            if p_y(20 downto 7) < c_nry then v_oa := '1'; else v_oa := '0'; end if;
                            if p_x(20 downto 7) >= c_hx then v_or := '1'; else v_or := '0'; end if;
                            if p_x(20 downto 7) < c_nhx then v_ol := '1'; else v_ol := '0'; end if;
                            v_inb := not (v_ob or v_oa or v_or or v_ol);
                            v_away := (v_ob and (not p_eyn)) or (v_oa and (p_eyn or p_eyz)) or
                                      (v_or and (not p_exn)) or (v_ol and (p_exn or p_exz));
                            if v_away = '1' then
                                ws <= W_SIDE;
                            else
                                e_v <= v_inb;
                                if v_inb = '1' then p_bc <= "11"; end if;
                                if p_n = 1 then ws <= W_SIDE; end if;
                            end if;
                        end if;
                end case;
            end if;

            -- geometry RAM address: the group's four words (sense x 64 + side x 4 + word)
            w_ra <= '0' & w_s & w_q & w_g(1 downto 0);
        end if;
    end process p_walk;
    o_gra  <= w_ra;
    o_busy <= '0' when ws = W_IDLE else '1';

    ---------------------------------------------------------------------------
    -- DISC PIPELINE
    ---------------------------------------------------------------------------
    p_disc : process(clk)
        variable v_xa, v_ya : signed(20 downto 0);
        variable v_dy  : signed(20 downto 0);
        variable v_ad  : unsigned(19 downto 0);
        variable v_fp  : signed(12 downto 0);
        variable v_u, v_v : signed(12 downto 0);
        variable v_col : unsigned(5 downto 0);
        variable v_row : unsigned(4 downto 0);
        variable v_d   : signed(12 downto 0);
        variable v_j   : unsigned(3 downto 0);
        variable v_m   : unsigned(39 downto 0);
        variable v_t   : unsigned(12 downto 0);
        variable v_s   : unsigned(13 downto 0);
        variable v_w   : unsigned(12 downto 0);
        variable v_mm  : signed(5 downto 0);
        variable v_g   : signed(7 downto 0);
        variable v_p   : signed(13 downto 0);
        variable v_e   : unsigned(9 downto 0);
        variable v_rk  : unsigned(12 downto 0);
    begin
        if rising_edge(clk) then
            dv(1) <= e_v;
            dv(2 to 13) <= dv(1 to 12);
            dl_wp <= dl_wp + 1;

            -- D1: x from the left edge (to the delay RAM), the camera cell, |dy|, r, the film position, the Osc sine
            v_xa := e_x + signed(resize(i_hw & "0000000", 21));
            d1_xq <= std_logic_vector(v_xa(20 downto 5));
            v_u := v_xa(19 downto 7);
            v_ya := e_y + i_yrow;
            v_v := v_ya(19 downto 7);
            if v_u(12) = '1' then v_col := (others => '0');
            elsif i_hd = '1' then
                if v_u(12 downto 11) /= "00" then v_col := (others => '1'); else v_col := unsigned(v_u(10 downto 5)); end if;
            else
                if v_u(12 downto 10) /= "000" then v_col := (others => '1'); else v_col := unsigned(v_u(9 downto 4)); end if;
            end if;
            if v_v(12) = '1' then v_row := (others => '0');
            elsif v_v(12 downto 10) /= "000" then v_row := (others => '1');
            else v_row := unsigned(v_v(9 downto 5)); end if;
            cba <= v_row & v_col;
            if e_y(20) = '1' then v_dy := -e_y; else v_dy := e_y; end if;
            v_ad := unsigned(v_dy(19 downto 0));
            if v_ad(19 downto 17) /= "000" then d1_dy <= (others => '1');
            else d1_dy <= v_ad(16 downto 5); end if;
            v_rk := f_t13(i_rtab, e_ri);
            d1_r <= v_rk(12 downto 2);
            case e_lab is
                when "00"   => d1_fp <= signed(resize(e_fp, 13)) - signed(resize(i_fpb, 13));
                when "10"   => d1_fp <= signed(resize(e_fp, 13)) + signed(resize(i_fpb, 13));
                when others => d1_fp <= signed(resize(e_fp, 13));
            end case;
            d1_osc <= C_MD_OSC(to_integer(e_os));

            -- D2: r + |dy|, r - |dy|, the hit
            d2_s <= resize(d1_r, 13) + resize(d1_dy, 13);
            v_d := signed(resize(d1_r, 13)) - signed(resize(d1_dy, 13));
            d2_d <= unsigned(v_d(11 downto 0));
            if v_d(12) = '0' and v_d /= 0 then d_hit(2) <= dv(1); else d_hit(2) <= '0'; end if;
            d_hit(3 to 14) <= d_hit(2 to 13);
            -- D3 .. D5: a = (r + dy)(r - dy), three 13 x 4 partial products
            d3_q0 <= resize(d2_s * d2_d(3 downto 0), 17);
            d3_q1 <= resize(d2_s * d2_d(7 downto 4), 17);
            d3_q2 <= resize(d2_s * d2_d(11 downto 8), 17);
            d4_t <= resize(d3_q0, 21) + shift_left(resize(d3_q1, 21), 4);
            d4_q2 <= d3_q2;
            d5_a <= resize(d4_t, 26) + shift_left(resize(d4_q2, 26), 8);
            -- D6: the leading pair j (a in [4^j, 4^(j+1)))
            v_j := (others => '0');
            for i in 0 to 12 loop
                if d5_a(2 * i + 1 downto 2 * i) /= "00" then v_j := to_unsigned(i, 4); end if;
            end loop;
            d6_j <= v_j; d6_a <= d5_a;
            -- D7: m = a normalised to [2^14, 2^16); the table address
            v_m := shift_left(resize(d6_a, 40), 14);
            v_m := shift_right(v_m, 2 * to_integer(d6_j));
            sq_a <= v_m(15 downto 8);
            d_fr(7) <= v_m(7 downto 0); d_fr(8) <= d_fr(7); d_fr(9) <= d_fr(8);
            d_j(7) <= d6_j;
            for k in 8 to 10 loop d_j(k) <= d_j(k - 1); end loop;
            -- D8: table; D9: fabric register
            d9_q <= sq_q;
            -- D10: sqrt(m) = T + slope x frac (Q4)
            v_t := resize(unsigned(d9_q(15 downto 4)), 13);
            v_s := resize((resize(unsigned(d9_q(3 downto 0)), 5) + 8) * d_fr(9), 14);
            d10_s <= v_t + resize(v_s(13 downto 8), 13);
            -- D11: dx = sqrt(a) (a Q4, dx vpx Q2) = sqrt(m) Q4 x 2^(j - 11)
            if d_j(10) >= 11 then
                v_w := shift_left(d10_s, to_integer(d_j(10)) - 11);
            else
                v_w := shift_right(d10_s, 11 - to_integer(d_j(10)));
            end if;
            d11_dx <= v_w;
            -- D12, D13: px per vpx (1, 2/3 ~ 1/2 + 1/8 + 1/32 + 1/128, 1/2)
            case i_kxc is
                when "00" => d12_a <= d11_dx; d12_b <= (others => '0');
                when "01" => d12_a <= shift_right(d11_dx, 1) + shift_right(d11_dx, 3);
                             d12_b <= shift_right(d11_dx, 5) + shift_right(d11_dx, 7);
                when others => d12_a <= shift_right(d11_dx, 1); d12_b <= (others => '0');
            end case;
            d13_dx <= d12_a + d12_b;
            d13_xq <= signed(dla_q);

            -- film side.  D2: the grid reads (cba registered at D1); D3: fabric register
            d_fp(2) <= d1_fp; d_fp(3 to 5) <= d_fp(2 to 4);
            d_osc(2) <= d1_osc; d_osc(3 to 4) <= d_osc(2 to 3);
            d3_l <= unsigned(i_cbq);
            -- D4: about the mean (Gel: mean - L, deeper where dark; Light: L - mean), or the Osc wave
            if i_cam = '0' then
                d4_d <= resize(d_osc(3), 9);
            elsif i_neg = '1' then
                d4_d <= signed(resize(i_mean, 9)) - signed(resize(d3_l & "0000", 9));
            else
                d4_d <= signed(resize(d3_l & "0000", 9)) - signed(resize(i_mean, 9));
            end if;
            -- D5: x G
            d5_m <= resize(d4_d * signed(resize(i_gain, 6)), 14);
            -- D6: m = (d G) >> 7 clipped to -12 .. 16 (Q4); depth g = g0 + m (>= 2); the palette address with the
            -- colour moved m / 4 along the grade
            if d5_m(13) = '1' and d5_m(12 downto 7) < "110100" then v_mm := to_signed(-12, 6);
            elsif d5_m(13) = '0' and d5_m(12 downto 7) > "010000" then v_mm := to_signed(16, 6);
            else v_mm := d5_m(12 downto 7); end if;
            v_g := signed(resize(i_gb, 8)) + resize(v_mm, 8);
            if v_g < 2 then d6_g <= to_unsigned(2, 6);
            elsif v_g > 32 then d6_g <= to_unsigned(32, 6);
            else d6_g <= unsigned(v_g(5 downto 0)); end if;
            v_fp := d_fp(5) + shift_left(resize(v_mm, 13), 3);
            if v_fp(12) = '1' then pl_a <= i_pal & "00000";
            elsif v_fp(11 downto 10) /= "00" then pl_a <= i_pal & "11111";
            else pl_a <= i_pal & unsigned(v_fp(9 downto 5)); end if;
            -- D7: the palette word lands; D8: registered
            d7_g <= d6_g; d8_g <= d7_g;
            d8_w <= pl_q;
            -- D9: the densities x g / 16 (6 bits each)
            for ch in 0 to 2 loop
                v_e := unsigned(d8_w(4 * ch + 3 downto 4 * ch)) * d8_g;
                d_w(9)(5 * ch + 4 downto 5 * ch) <= std_logic_vector(v_e(8 downto 4));
            end loop;
            d_w(10 to 13) <= d_w(9 to 12);

            -- D14: the edges
            q_v <= d_hit(13);
            q_xl <= d13_xq - signed(resize(d13_dx, 16));
            q_xr <= d13_xq + signed(resize(d13_dx, 16));
            q_w <= d_w(13);
        end if;
    end process p_disc;

    o_cba <= cba;
    o_dv <= q_v; o_dxl <= q_xl; o_dxr <= q_xr; o_dw <= q_w;

end architecture rtl;
