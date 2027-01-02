Splat v0.1.0 (com.czartroniks.splat) - concept round 24
v0.1.2 (2027-01-02): named settings.
  K4 Colour has 6 named settings (Own, Spectrum, Ember, Ice, Acid, Violet) instead of numbers; it starts on Own as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.1's, repacked (compared, identical).
An oil painting of the picture that you can walk round. 64 x 36 cells (48 x 36 on 4:3 SD), each one soft brush stroke in the
cell's mean colour, lying along the edges there and hung at a distance given by its light. Turning the view slides each stroke
sideways by its distance; the columns are painted far side to near side, so near strokes cover far ones with nothing sorted.
No frame memory: the paint is made two lines at a time, one row ahead.

v0.1.1: the first and last pixel of every line are as light as their neighbours. The output's [1 2 1] took black from outside the picture,
which made the outermost column on each side a quarter too dark; now the edge pixel is its own neighbour (p_out). Nothing else in the picture
changes: 0.1.0 and 0.1.1 compared in simulation, three presets at 720p60 and 480i, no other pixel differs.
Build of 0.1.1 (stock LZX, seed 1). Everything further down is of the versions before.
  config           Fmax MHz   LC     RAM
  HD Analog         84.98      7,117  28
  HD HDMI           87.70      7,124  28
  HD Dual           77.38      7,250  29
  HD Standalone     80.30      7,022  28
  SD Analog         83.11      7,301  29
  SD HDMI           85.79      7,204  31
  SD Dual           85.85      7,380  32
  SD Standalone     80.30      7,204  31
  HD HDMI HSYNC pin skew -0.80 ns (good is above about -1.1).

CONTROLS
K1 Size (84 %)  K2 Depth (50 %)  K3 Quill (56 %: short and stubby to long and thin at every Turn, and how
much strokes grow as the view turns; Dot: flat to tall grains)  K4 Colour 1..6 Own, Spectrum, Ember,
Ice, Acid, Violet  K5 Sway (25 %, 0 = still)  K6 Camera (100 %; 0 = one grey, strokes follow a slow field of curves)
S7 Near Bright / Dark  S8 Ground Black / Paper  S9 Stroke Brush / Dot  S10 Side Left / Right  S11 Source Video / Osc
P12 Turn (14 %; 0 = head-on oil painting, 100 % = sixty degrees)
Presets Init, Oil, Quills, Dots, Paper, Embers.

BUILD (stock, seed 1, after the K3 change)
HD Analog 81.71 MHz 7131 LC 28 RAM   SD Analog 85.94 / 7302 / 29   HD HDMI 87.93 / 7130 / 28   SD HDMI 83.30 / 7198 / 31
HD Dual 87.70 / 7255 / 29   SD Dual 84.95 / 7362 / 32 (all 32)   HD Standalone 81.63 / 7031 / 28   SD Standalone 78.80 / 7191 / 31
HD HDMI HSYNC +0.21 ns at seed 1 (good above about -1.1).
The build before the K3 change is kept in .splat_work/v1_keep/.

K3 QUILL: length x (0.686 + k^2), zero change at 56 %; above that also thinner (down to x0.66) so the painted area, and the
painter's time, stay about the same. SD: the growth is capped by Size and Turn (GMAX), because a 480i row has no time for more strokes.
SD changes at K3's default: Quills, Embers and Paper strokes 2-4 % shorter, and shorter near Size 100 %. HD shapes at the default are identical.

HOW IT WORKS
- Capture: 8 x 8 samples a cell (4 lines on interlaced), colour sums and the edge tensor (gx2-gy2, 2gxgy, T).
- p_str: at the end of a cell row, 8 clocks a cell; light 1/4 a field, chroma 1/16, angle (16) and strength (4) one class a
  field with hysteresis. New strokes go four rows further back in a 40-row ring, so a stroke never changes half way through a
  field (without the ring every long stroke was torn at cell-row borders). SD does 24 cells with one row and 24 with the next.
- p_ctl's machine: 98 instructions, code and tables in one block RAM, works out 256 shapes in vertical blanking (about one
  field at 1080p, two to three on SD).
- p_walk tests one stroke a clock; p_geo works out a hit every five clocks with one multiplier; p_pnt read-blend-write, 4 px a
  clock, 6 deep.
- Clocks used by the busiest row at Size 100 %, Quill 100 %, four scenes, Turn 0 to 100 %: 1080p 3,864 of 4,400; 720p 2,581 of
  3,300 (earlier 2,847); NTSC 1,672 of 1,716. If a row ever overruns, its nearest strokes are missing on that row. The build before
  the K3 change did overrun at NTSC there (8 of 1,452 rows at Turn 14 %).

CHECKS: painter against a numpy model, 675 rows / 81,573 strokes at 480p, 0 words differ. No overrun in any of 23 load runs (NTSC 12 fields each, HD 1-2).
Still noisy scene, 720p, field to field: Init 0.03 %, Oil 0.00 %, Quills 0.38 % of the picture changes by more than 0.12.

DIFFERS FROM THE PAGE
- The page's extra length for the brightest strokes ("big") is left out: bright near faces are a little less closed.
- Stroke length is clamped at 60 bins of 2 px (SD about 37 px): at Turn 100 % quills are shorter than the page's.
- Paint is 7-bit light and 5-bit colour: whites come out slightly dimmer and a touch green, faint ground wash is nearly grey.
- Sway never carries the view across head-on.
- Osc shows broader waves of light than the page's round lamps.
SD: the 4:3 middle, 48 columns; edges are 2-line steps (4 frame lines on interlaced sources).
- Shape engine against its integer model after settling (NTSC): 142 to 150 shapes at each of six settings (two of them with the final SD cap), 0 differ.

Review (2026-12-22): all seven page pictures, K3 / K5 / P12 and the walking figure in Quills looked at on the final
source; the sizes and the other controls on the build before K3's last change. The same input every field with Sway 0
gives identical fields at 720p. At 480p, with random codes in the blanking, 3,990 samples in the last 53 columns change by
at most 32 of 1,023: probably a blanking sample in the last cells' sums (not traced). HD is clean.
