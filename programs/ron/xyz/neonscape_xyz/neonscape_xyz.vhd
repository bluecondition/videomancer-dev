-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Neonscape XYZ v0.1.0 -- the wireframe landscapes of Neonscape for an X-Y monitor: 1 V R = X, G = Y, B = Z (beam level).
-- A floor that flies toward the viewer, two ranges of mesh mountains or a city, palms, a car, a sun of lines or a moon,
-- clouds, birds, stars or rain.  Nothing is scanned: the beam draws the lines one after another.
--
--   K1  Land     Open, Hills, Ranges, Metro, Valley, Palms, Strip, Tunnel
--   K2  Sky      Sun, Sun Clouds, Sun Birds, Dusk, Moon, Moon Clouds, Storm, Stars
--   K3  Fill     outlines only .. every line, object after object
--   K4  Speed    back .. still .. forward               K5  Sheen    bands of light that travel over the lines
--   K6  Camera   lights the lines and lifts the ridges and roofs
--   S7  Jacks    X Y Z / Z Y X (the other order of the colour pair)     S8  Skin   Solid / Glass
--   S9  View     Drive / Pan (sideways, car from the side)              S10 Ground Grid / Lake (a mirror)
--   S11 Source   Video / Osc                            P12 HORIZON  low .. high
--
-- The machine is xyb_land.vhd, the scene gen/nsprog.py (art, vertices and strokes, written into land_pkg.vhd).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.all;

architecture neonscape_xyz of program_top is
begin
    land : entity work.xyb_land
        port map (clk => clk, registers_in => registers_in, data_in => data_in, data_out => data_out);
end architecture neonscape_xyz;
