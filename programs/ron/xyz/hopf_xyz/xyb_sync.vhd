-- XY beam programs - timing
-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Shared by the programs in programs/ron/xyz that draw lines with the beam of an X-Y monitor.  They take only
-- the timing of the input (and its brightness): every active video line is one time slot for the beam.
--
--   syncs   delayed by G_LAT, the program's processing delay
--   avid    generated: a fixed width a field, and always the same hsync -> avid parity.  The analog encoder pairs
--           its two colour samples from hsync, and here those samples are X and Z: a line whose avid wanders a
--           clock would swap them.
--   cb_r    which of the two bus halves is which (see xgl_out_matrix).  HDMI builds: from the measured parity, so
--           a build that captures hsync or avid a clock late is still right.  Others: as measured by M. Rempes.
--   go      one clock at the start of every active line     zgo   one clock at the start of the vertical blanking

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity xyb_sync is
    generic (
        G_LAT  : integer := 24;
        G_HDMI : boolean := false
    );
    port (
        clk       : in  std_logic;
        tid       : in  std_logic_vector(3 downto 0);          -- registers_in(8)
        swap      : in  std_logic;                             -- the other way round
        hsync_n   : in  std_logic;
        vsync_n   : in  std_logic;
        avid      : in  std_logic;
        field_n   : in  std_logic;
        q_hsync_n : out std_logic;
        q_vsync_n : out std_logic;
        q_avid    : out std_logic;
        q_field_n : out std_logic;
        act       : out std_logic;                             -- q_avid a clock early
        inj       : out std_logic_vector(2 downto 0);          -- random bits in hsync
        sd        : out std_logic;                             -- 480i, 576i
        cb_r      : out std_logic;
        fmt       : out unsigned(1 downto 0);                  -- 0: 720 pixels a line, 1: 1280, 2: 1920
        go        : out std_logic;
        zone      : out std_logic;
        zgo       : out std_logic;
        tick      : out unsigned(9 downto 0)                   -- a field in 2^-14 s
    );
end entity xyb_sync;

architecture rtl of xyb_sync is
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
    signal s_sd   : std_logic := '0';
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);
    signal s_fmt  : unsigned(1 downto 0) := "01";
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(4 downto 0) := (others => '0');
    signal g_cnt  : unsigned(11 downto 0) := (others => '0');
    signal g_start : std_logic;
    signal s_rnd  : std_logic_vector(15 downto 0) := x"ACE1";
    type t_sync is array (0 to G_LAT - 1) of std_logic_vector(2 downto 0);
    signal s_sync : t_sync := (others => (others => '1'));
    signal s_av   : std_logic_vector(1 to G_LAT - 6) := (others => '0');
begin
    process(clk)
    begin
        if rising_edge(clk) then
            tick <= f_tick(tid);
            if tid = "0000" or tid = "1000" then s_sd <= '1'; else s_sd <= '0'; end if;

            -- vertical blanking: no avid for 1024 clocks
            if avid = '1' then
                s_idle <= (others => '0');
            elsif s_idle /= 1023 then
                s_idle <= s_idle + 1;
            end if;
            if s_idle = 1023 then s_zone <= '1'; else s_zone <= '0'; end if;
            s_zone_d <= s_zone;
            zgo <= s_zone and not s_zone_d;

            -- width: the longest line of the field
            if avid = '1' then
                s_hcnt <= s_hcnt + 1;
            elsif g_avq = '1' then
                if s_hcnt > s_wmax then s_wmax <= s_hcnt; end if;
                s_hcnt <= (others => '0');
            end if;
            if s_zone = '1' and s_zone_d = '0' then
                s_w <= s_wmax; s_wmax <= (others => '0');
            end if;
            if s_w >= 1600 then s_fmt <= "10"; elsif s_w >= 1000 then s_fmt <= "01"; else s_fmt <= "00"; end if;

            -- generated avid: 6 clocks after the source's first sample, 7 on a line of the other parity
            g_hsq <= hsync_n;
            g_hsr <= g_hsq and not hsync_n;
            g_avq <= avid;
            g_avr <= avid and not g_avq;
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
                if g_ph = '1' then                              -- an even count from hsync to avid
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
            go <= g_start;

            s_av <= g_avid & s_av(1 to G_LAT - 7);
            s_sync(0) <= field_n & vsync_n & hsync_n;
            for i in 1 to G_LAT - 1 loop
                s_sync(i) <= s_sync(i - 1);
            end loop;

            s_rnd <= s_rnd(14 downto 0) & (s_rnd(15) xor s_rnd(13) xor s_rnd(12) xor s_rnd(10));
            if hsync_n = '0' then inj <= s_rnd(2 downto 0); else inj <= "000"; end if;

            if s_sd = '1' then
                cb_r <= not swap;
            elsif G_HDMI then
                cb_r <= g_par xor swap;
            else
                cb_r <= swap;
            end if;
        end if;
    end process;
    g_start   <= '1' when (g_sel = '0' and g_rsr(3) = '1') or (g_sel = '1' and g_rsr(4) = '1') else '0';
    q_hsync_n <= s_sync(G_LAT - 1)(0);
    q_vsync_n <= s_sync(G_LAT - 1)(1);
    q_field_n <= s_sync(G_LAT - 1)(2);
    q_avid    <= s_av(G_LAT - 6);
    act       <= s_av(G_LAT - 7);
    sd        <= s_sd;
    fmt       <= s_fmt;
    zone      <= s_zone;
end architecture rtl;
