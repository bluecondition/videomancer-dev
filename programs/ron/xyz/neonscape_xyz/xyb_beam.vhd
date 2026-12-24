-- XY beam programs - soft beam and output
-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- x, y (0 .. 8191, y down) and the beam level z (0 .. 255) go in, the three bus values for the encoder come out.
-- X, Y and Z reach the jacks through one luma and two colour paths that do not settle together, so a hard step
-- on Z throws the beam aside for an instant (found by M. Rempes: wfr_beam / wfl_beam in the Wireframe and
-- Wireflight programs).  As there, Z passes two running means and fades in an S curve, 64 clocks at HD, 32 at
-- SD; x and y wait until the fade is centred on the step.  The delays are rings in block RAM.
-- z belongs to the x, y of G_ZLAG clocks ago.  A stroke that must join another has to overlap it by one fade.
-- The picture takes 7/8 of the swing, from 3 % to 91 % of it: at HD the encoder's colour codes do not reach the
-- far corners of the full square (X stops at 92 % along the top, and Z cannot go below 6 % at the bottom right),
-- and there a dark beam would leave a dot.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity xyb_beam is
    generic (G_ZLAG : integer := 20);
    port (
        clk  : in  std_logic;
        sd   : in  std_logic;                                   -- the encoder's SD gains
        cb_r : in  std_logic;
        long : in  std_logic;                                   -- '1': the HD fades
        act  : in  std_logic;                                   -- active video a clock before o_r, o_g, o_b
        inj  : in  std_logic_vector(2 downto 0);
        x    : in  unsigned(12 downto 0);
        y    : in  unsigned(12 downto 0);
        z    : in  unsigned(7 downto 0);
        o_r  : out unsigned(9 downto 0);
        o_g  : out unsigned(9 downto 0);
        o_b  : out unsigned(9 downto 0)
    );
end entity xyb_beam;

architecture rtl of xyb_beam is
    -- X and Y arrive about 67 ns after Z (M. Rempes): they are sent that much earlier (5 clocks at HD, 1 at SD)
    constant C_XYH : integer := G_ZLAG + 32 + 1 - 5;
    constant C_XYS : integer := G_ZLAG + 16 + 1 - 1;
    type t_ram is array (0 to 255) of std_logic_vector(15 downto 0);
    signal r_x, r_y, r_z : t_ram := (others => (others => '0'));
    attribute no_rw_check : boolean;
    attribute no_rw_check of r_x : signal is true;
    attribute no_rw_check of r_y : signal is true;
    attribute no_rw_check of r_z : signal is true;
    signal q_x, q_y, q_z : std_logic_vector(15 downto 0) := (others => '0');
    signal wp, rp, rz    : unsigned(7 downto 0) := (others => '0');
    signal f_x, f_y      : unsigned(12 downto 0) := (others => '0');
    signal g_x, g_y      : unsigned(12 downto 0) := (others => '0');
    signal f_z0, f_z1    : unsigned(7 downto 0) := (others => '0');       -- the samples that leave the means
    signal s_d1, s_d2    : signed(8 downto 0) := (others => '0');
    signal s_s1, s_s2    : unsigned(12 downto 0) := (others => '0');
    signal s_m1          : unsigned(7 downto 0) := (others => '0');
    signal s_off         : unsigned(6 downto 0) := (others => '0');       -- clocks with the beam off
    signal s_z13         : unsigned(12 downto 0) := (others => '0');
    -- 256 + v x 7/8 = v - (v / 8 - 256)
    function f_fit(v : unsigned(12 downto 0)) return unsigned is
        variable c : std_logic_vector(10 downto 0);
    begin
        c := (not v(12) and not v(11)) & (v(12) xnor v(11)) & (not v(11)) & std_logic_vector(v(10 downto 3));
        return unsigned(signed(v) - resize(signed(c), 13));
    end function;
begin
    process(clk)
    begin
        if rising_edge(clk) then
            q_x <= r_x(to_integer(rp));
            r_x(to_integer(wp)) <= "000" & std_logic_vector(x);
        end if;
    end process;
    process(clk)
    begin
        if rising_edge(clk) then
            q_y <= r_y(to_integer(rp));
            r_y(to_integer(wp)) <= "000" & std_logic_vector(y);
        end if;
    end process;
    process(clk)
    begin
        if rising_edge(clk) then
            q_z <= r_z(to_integer(rz));
            r_z(to_integer(wp)) <= std_logic_vector(z) & std_logic_vector(s_m1);
        end if;
    end process;

    process(clk)
    begin
        if rising_edge(clk) then
            wp <= wp + 1;
            if long = '1' then
                rp <= wp - to_unsigned(C_XYH, 8);
                rz <= wp - to_unsigned(29, 8);
            else
                rp <= wp - to_unsigned(C_XYS, 8);
                rz <= wp - to_unsigned(13, 8);
            end if;
            f_x  <= unsigned(q_x(12 downto 0));
            f_y  <= unsigned(q_y(12 downto 0));
            g_x  <= f_fit(f_x);
            g_y  <= f_fit(f_y);
            f_z0 <= unsigned(q_z(15 downto 8));
            f_z1 <= unsigned(q_z(7 downto 0));
            -- the two means
            s_d1 <= signed('0' & z) - signed('0' & f_z0);
            s_d2 <= signed('0' & s_m1) - signed('0' & f_z1);
            s_s1 <= unsigned(signed(s_s1) + resize(s_d1, 13));
            s_s2 <= unsigned(signed(s_s2) + resize(s_d2, 13));
            if long = '1' then
                s_m1  <= s_s1(12 downto 5);
                s_z13 <= s_s2;
            else
                s_m1  <= s_s1(11 downto 4);
                s_z13 <= s_s2(11 downto 0) & '0';
            end if;
            -- a clean start before every stroke, whatever a glitch left behind
            if z /= 0 then
                s_off <= (others => '0');
            elsif s_off /= 127 then
                s_off <= s_off + 1;
            else
                s_s1 <= (others => '0');
                s_s2 <= (others => '0');
            end if;
        end if;
    end process;

    out_matrix : entity work.xgl_out_matrix
        port map (clk => clk, sd => sd, cb_r => cb_r, act => act, inj => inj,
                  x => g_x, y => g_y, z => s_z13, o_r => o_r, o_g => o_g, o_b => o_b);
end architecture rtl;
