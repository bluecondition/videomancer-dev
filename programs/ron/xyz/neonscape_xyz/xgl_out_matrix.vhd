-- XYZ Globe - analog output matrix
-- Copyright (C) 2026 M. Rempes
-- SPDX-License-Identifier: GPL-3.0-only
--
-- The Videomancer analog encoder decodes the GBR core's 4:2:2 bus as BT.601
-- YCbCr (Y = bus G) before its DACs, so plain X / Y / Z on R / G / B arrive
-- mixed on the 1V jacks. This stage sends the inverse so the jacks carry
-- R = X, G = Y, B = Z. Measured on the scope (fw 1.0.2, 2026-12-20):
--   SD (NTSC, PAL): Cb = bus R, Cr = bus B; kcr 742, kcb 587 (Q10)
--   HD / ED       : Cb = bus B, Cr = bus R; kcr 789, kcb 622 (Q10)
--   HD on HDMI in : Cb = bus R, Cr = bus B, HD gains (by eye, 2026-12-23)
-- The encoder's bus is 8 bits wide: the part cut off is added to the next
-- sample, so slanted lines stay straight on average instead of turning into
-- stairs. Colour is sent every second clock, bus B on the first pixel and bus R
-- on the second: only the sample that is sent takes part.
-- Constant coefficients as shift-adds (no multipliers). Latency 8 clocks.
--
-- Changed 2026-12-24 (czartroniks), same values out: the sums of a colour
-- difference and its own multiples (3, 21, 26 dx; 9 dz) are formed on the difference + 8192.
-- On a signed number the sign lands on two inputs of one logic cell, and nextpnr's
-- default router can hang on that.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity xgl_out_matrix is
    port (
        clk   : in  std_logic;
        sd    : in  std_logic;                 -- '1' = SD calibration
        cb_r  : in  std_logic;                 -- '1' = Cb on bus R (SD, HDMI in)
        act   : in  std_logic;                 -- active video, one clock before o_r / o_g / o_b
        inj   : in  std_logic_vector(2 downto 0);  -- random bits during sync, else 0
        x     : in  unsigned(12 downto 0);
        y     : in  unsigned(12 downto 0);
        z     : in  unsigned(12 downto 0);
        o_r   : out unsigned(9 downto 0);      -- 8 bits, two zeros
        o_g   : out unsigned(9 downto 0);
        o_b   : out unsigned(9 downto 0)
    );
end entity xgl_out_matrix;

architecture rtl of xgl_out_matrix is
    subtype t_s is signed(25 downto 0);
    signal s1_a, s1_b, s1_c : t_s := (others => '0');
    signal s1_x, s1_z, s2_x, s2_z : unsigned(12 downto 0) := (others => '0');
    signal s2_yc, s3_yc, s4_yc, s5_yc : unsigned(12 downto 0) := (others => '0');
    signal s3_dx, s3_dz : t_s := (others => '0');
    signal s4_crh, s4_crt, s4_cbh, s4_cbt : t_s := (others => '0');
    signal s5_cr, s5_cb : t_s := (others => '0');
    signal s6_yc : unsigned(12 downto 0) := (others => '0');
    signal s6_cr, s6_cb : unsigned(12 downto 0) := (others => '0');
    signal s7_r, s7_g, s7_b : unsigned(12 downto 0) := (others => '0');
    signal s8_r, s8_g, s8_b : unsigned(7 downto 0) := (others => '0');
    signal s_er, s_eg, s_eb : unsigned(4 downto 0) := (others => '0');
    signal s_pair : std_logic := '0';
    -- rounding + 512 offset in one constant (Q10)
    constant C_OFS : integer := 512 + 8 * 512 * 1024;
    -- the same less the + 8192 in s4_crh (x 768), s4_crt (x -26 SD, x 21 HD) and s4_cbt (x 1 SD, x 36 HD)
    constant C_OFR  : integer := C_OFS - 768 * 8192;
    signal s_ofb, s_ofr : t_s := (others => '0');

    function sh(v : t_s; n : natural) return t_s is
    begin
        return shift_left(v, n);
    end function;

    function f_u(v : unsigned(12 downto 0)) return t_s is
    begin
        return resize(signed('0' & v), 26);
    end function;

    -- a colour difference + 8192
    function f_o(v : t_s) return t_s is
        variable r : t_s := (others => '0');
    begin
        r(13) := not v(13); r(12 downto 0) := v(12 downto 0);
        return r;
    end function;

    function f_clip(p : t_s) return unsigned is
        variable v : t_s;
    begin
        v := shift_right(p, 10);
        if v < 0 then return to_unsigned(0, 13); end if;
        if v > 8191 then return to_unsigned(8191, 13); end if;
        return unsigned(v(12 downto 0));
    end function;
    -- value plus the error so far: 8 bits (clipped) and the new error
    function f_carry(d : unsigned(12 downto 0); e : unsigned(4 downto 0)) return unsigned is
        variable v : unsigned(13 downto 0);
    begin
        v := resize(d, 14) + e;
        if v(13) = '1' then v(12 downto 5) := (others => '1'); end if;
        return v(12 downto 0);
    end function;
begin
    process(clk)
        variable vx, vy, vz, vs : t_s;
        variable vc : unsigned(12 downto 0);
    begin
        if rising_edge(clk) then
            -- 1: luma partials, BT.601 Q10: 306 X + 601 Y + 117 Z
            vx := f_u(x); vy := f_u(y); vz := f_u(z);
            s1_a <= sh(vx, 8) + sh(vx, 5) + sh(vx, 4) + sh(vx, 1);              -- 306
            s1_b <= sh(vy, 9) + sh(vy, 6) + sh(vy, 4) + sh(vy, 3) + vy;         -- 601
            s1_c <= sh(vz, 7) - sh(vz, 3) - sh(vz, 1) - vz;                     -- 117
            s1_x <= x; s1_z <= z;
            -- 2: luma
            vs := shift_right(s1_a + s1_b + s1_c + 512, 10);
            if vs < 0 then
                s2_yc <= (others => '0');
            elsif vs > 8191 then
                s2_yc <= to_unsigned(8191, 13);
            else
                s2_yc <= unsigned(vs(12 downto 0));
            end if;
            s2_x <= s1_x; s2_z <= s1_z;
            -- 3: colour differences
            s3_dx <= f_u(s2_x) - f_u(s2_yc);
            s3_dz <= f_u(s2_z) - f_u(s2_yc);
            s3_yc <= s2_yc;
            -- 4: scaled, head + calibration tail
            --   kcr: 768 - 26 = 742 (SD), 768 + 21 = 789 (HD)
            --   kcb: 586 + 1 = 587 (SD), 586 + 36 = 622 (HD)
            s4_crh <= sh(f_o(s3_dx), 9) + sh(f_o(s3_dx), 8);
            s4_cbh <= sh(s3_dz, 9) + sh(s3_dz, 6) + sh(s3_dz, 3) + sh(s3_dz, 1);
            if sd = '1' then
                s4_crt <= -(sh(f_o(s3_dx), 4) + sh(f_o(s3_dx), 3) + sh(f_o(s3_dx), 1));
                s_ofr  <= to_signed(C_OFR + 26 * 8192, 26);
                s4_cbt <= f_o(s3_dz);
                s_ofb  <= to_signed(C_OFS - 8192, 26);
            else
                s4_crt <= sh(f_o(s3_dx), 4) + sh(f_o(s3_dx), 2) + f_o(s3_dx);
                s_ofr  <= to_signed(C_OFR - 21 * 8192, 26);
                s4_cbt <= sh(f_o(s3_dz), 5) + sh(f_o(s3_dz), 2);
                s_ofb  <= to_signed(C_OFS - 36 * 8192, 26);
            end if;
            s4_yc <= s3_yc;
            -- 5: sum and offset
            s5_cr <= s4_crh + s4_crt + s_ofr;
            s5_cb <= s4_cbh + s4_cbt + s_ofb;
            s5_yc <= s4_yc;
            -- 6: clip
            s6_cr <= f_clip(s5_cr);
            s6_cb <= f_clip(s5_cb);
            s6_yc <= s5_yc;
            -- 7: slot order
            s7_g <= s6_yc;
            if cb_r = '1' then
                s7_r <= s6_cb; s7_b <= s6_cr;
            else
                s7_r <= s6_cr; s7_b <= s6_cb;
            end if;
            -- 8: 8 bits, error carried on
            vc := f_carry(s7_g, s_eg);
            s8_g <= vc(12 downto 5); s_eg <= (vc(4) xor inj(0)) & vc(3 downto 0);
            s_pair <= act and not s_pair;
            if s_pair = '1' then
                vc := f_carry(s7_r, s_er);
                s8_r <= vc(12 downto 5); s_er <= (vc(4) xor inj(1)) & vc(3 downto 0);
            else
                vc := f_carry(s7_b, s_eb);
                s8_b <= vc(12 downto 5); s_eb <= (vc(4) xor inj(2)) & vc(3 downto 0);
            end if;
        end if;
    end process;
    o_r <= s8_r & "00";
    o_g <= s8_g & "00";
    o_b <= s8_b & "00";
end architecture rtl;
