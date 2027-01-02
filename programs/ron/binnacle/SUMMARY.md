BINNACLE (programs/ron root)
v0.1.1 (2027-01-02): named settings.
  K1 Style has 16 named settings (Starship, Tactical, Sixties, Targeting, Alien, Terminal, Glass, Engineering, Fleet, Neon, Mainframe, Medical, Sonar, Cockpit, Synth, Hunter) instead of numbers; it starts on Starship as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.0's, repacked (compared, identical).
v0.1.0 built 2026-12-19. Helm's sibling (programs/ron/helm): the scope screens.

Why two programs
  Ron on Helm v0.1.0 (2026-12-19) wanted everything that had been cut back (the scopes, graph traces, Mirror,
  readouts, captions), more visual complexity and smooth (antialiased) buttons. All of it with smooth edges
  does not fit one chip, so Ron chose two programs: Helm keeps the control banks; Binnacle gets "radar
  sweeps, ring gauges, dials, clock face, pie charts; graph traces and Mirror; same styles and smooth edges,
  fewer text rows". To fit with every one of those, Binnacle has no text at all (see Fit).

What it does
  A whole-screen instrument wall, drawn fresh every field: the squarish panels become round scopes (radar
  sweeps with a fading trail and camera blips, ring gauges, dials with ticks, dots and dashes, a clock face
  with hour, minute and second hands, pie charts, crosshairs), the long ones graph traces, the thin ones
  bar meters and light grids, in banks bound by elbow bars, boxes, brackets, bezels, header bars, chamfers or
  hazard stripes. Every round shape has a smooth edge. The camera drives the instruments: blips light where
  the picture is bright under the scope, traces follow the picture along their line, meters and lights read
  it at their own place. P12 pushes every value at once; past 80 % (display) the room goes to red alert.
  No text: Helm has the words, labels and readouts.

Controls
  K1 Style, 16 (each its own palette, frames, round or square, solid or line, gap, stroke, instrument mix,
     scope faces, ring row, background, blink rate): the same sixteen names as Helm (starship .. hunter),
     with scope-heavy kind tables.
  K2 Layout, 64 per style. K3 Density. K4 Colour (1 = the style's own palette, then the other 15).
  K5 Motion: sweeps, traces, blink, LFOs, 1/4 x .. 4 x. K6 Camera, default 100 %.
  S7 Scopes Native / Swapped: every scope's face bits inverted (sweep and pie <-> hands and crosshair).
  S8 Fill Native / Inverse (solid <-> line).
  S9 Gauges Native / Swapped: the scopes' ring rows, the trace looks (line <-> stepped bars, line over a
     fill <-> solid) and the meter looks (bar <-> slider, LED segments <-> framed fill).
  S10 Mirror Off / On: the left half's layout folded onto the right (the camera is not mirrored).
  S11 Source Video / Osc. P12 Level, -100 .. +100 %, red alert past 80 %.
  Presets: Init, Red Alert, Tactical, Sonar Room, Symmetric, Big Scopes, Medical.

Engine (processing_delay_clks 40)
  Helm's layout, frame, element, value, camera and output stages, with these differences:
  Kinds: scope, meter, light, trace (Helm's buttons, bars, text rows and readouts are not here). A scope
    needs a panel two cells or more each way and no more than 2:1, else it becomes a trace (or a meter when
    one cell thin); a trace is one instrument filling its panel, a screen with quarter-rounded corners.
  CORDIC, S12 .. S22, in place of Helm's three-form distance: the corner (or scope-centre) offsets folded
    into the first octant, eight vectoring rotations, each ONE adder of a conditionally inverted operand
    (x + (y >> i xor m) + m, the + m a carry in at an extra low bit); y narrows a bit a rotation, x is
    updated in rotations 1 .. 5 only. Radius in eighths of a unit (gain 1 - 1/8 - 1/64), angle in 1/1024
    turn from a 256 x 8 table of the eight decisions (one block RAM; replaced seven 11-bit angle adders).
  Scope tests at S21: hands against three clock accumulators (17 per second / minute / 12 minutes, set back
    each minute, hour and midnight), the sweep and its trail against a phase, the pie against an 8-bit
    triangle share, ring bands by the scope's size (8 .. 128 units) drawn by the style's ring row (thin,
    double, ticks, dots, dashes; 16 x 3-bit table), blips as discs in the camera's 32-unit cells.
  Traces: two waves along the line with the camera's column, a stroke between this column's level and the
    last (t / 2 + 1 each side), a 32-unit grid.
  Mirror: the layout generator works on half the columns; the pixel path folds x past the middle, the
    quadrant bits and element columns follow, the camera address is not folded.
  The latency's padding to a multiple of 4 is taken on the source syncs (2 bits) ahead of the generated
    avid, not on the colour path.

Fit (pack-only HD Analog LC: full-chip synthesis + nextpnr --pack-only, .binnacle_work/run.sh)
  First port 8,752 -> one-adder rotations 8,290 -> cheaper bands, hands, cap 8,172 -> angle table 8,105
  (+1 block RAM) -> small rewrites (blip disc from a 32-row width table, the slider cap and inner-edge
  distance in narrow arithmetic) 8,092 -> no text 7,345 (24 block RAMs) -> latency padding on the syncs
  7,313. Ablation costs (8,105 .. 8,172 base): all text 649 (frame labels alone ~300, text rows + readouts
  346), scope angle features 285, traces 214, clock hands 131, Mirror 95, lights 8. Only "no text" fit with
  every scope feature Ron listed. Standalone: no read-during-write emulation, dupin clean.

Build (stock LZX, router1), [firmware] seed = 3, every config on seed 3, no fallback:
    HD Analog      80.08 MHz  7,321 LC  24 EBR
    SD Analog      78.97 MHz  7,459 LC  25 EBR
    HD HDMI        79.97 MHz  7,305 LC  24 EBR
    SD HDMI        82.67 MHz  7,349 LC  27 EBR
    HD Dual        78.80 MHz  7,429 LC  25 EBR
    SD Dual        77.94 MHz  7,562 LC  28 EBR
    HD Standalone  80.02 MHz  7,374 LC  24 EBR
    SD Standalone  82.53 MHz  7,503 LC  27 EBR
  Why seed 3: on seed 1 HD Dual missed (73.43 MHz), on seed 2 HD HDMI (73.04; HD Standalone also ran into
  the 300-s limit there, the core's own self-add). HD HDMI HSYNC at seed 3: -0.71 ns from the encoder clock
  (data -3.75 .. -1.90). Binnacle reads only the camera's luma, so a placement-dependent U/V swap at the
  decoder capture (rainpane) cannot change its colours; it draws its own parity-locked avid.

Sims (1080p dec 2 = the top-left quarter at full scale; 480p and 720p dec 1 whole frames)
  Scopes: rings, ticks, sweep with a fading trail, blips, pie, crosshair and the circle rims all smooth;
  traces, sliders, LED and bar meters, light grids; Mirror folds the layout (480p). The first renders had
  traces in full-round styles clipped to a circle; traces now get quarter-rounded screen corners.

To look at on hardware
  The scopes' rings and hands at 1080 vs 720 / SD (SD uses the half-rate edge ramp); the clock hands run
  from power-up time (no real clock); HD HDMI bars from the moving sweeps (chroma [1 2 2 2 1], luma sharp).
