-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Outrun XYZ v0.1.1 -- the neon grid of Outrun for an X-Y monitor: 1 V R = X, G = Y, B = Z (beam level).
-- A mesh of 16 rows and 29 lanes flies toward the viewer over rolling hills, with real hidden lines; a sun of lines
-- stands on the horizon.  Nothing is scanned: the beam draws the lines one after another.
--
--   K1  Scale    height of the eye: 6 cells .. 1 cell   K2  Sun      none, outline, 1 .. 31 lines
--   K3  Horizon  low .. high                            K4  Rate     flight, back .. still .. forward
--   K5  Spread   hills 0 .. 1/2 wave a cell             K6  Camera   lifts the ground and lights its lines
--   S7  Jacks    X Y Z / Z Y X (the other order of the colour pair)     S8  Field  Linear / Radial
--   S9  Space    Sky / Tunnel                           S10 Wave     Smooth / Step
--   S11 Source   Video / Osc                            P12 TERRAIN  height of the hills
--
-- The machine is xyb_land.vhd, the scene gen/orprog.py (vertices and strokes, written into land_pkg.vhd).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.all;

architecture outrun_xyz of program_top is
begin
    land : entity work.xyb_land
        port map (clk => clk, registers_in => registers_in, data_in => data_in, data_out => data_out);
end architecture outrun_xyz;
