HELM (programs/ron root)
v0.2.1 (2027-01-02): named settings.
  K1 Style has 16 named settings (Starship, Tactical, Sixties, Targeting, Alien, Terminal, Glass, Engineering, Fleet, Neon, Mainframe, Medical, Sonar, Cockpit, Synth, Hunter) instead of numbers; it starts on Starship as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.2.0's, repacked (compared, identical).
v0.1.0 built 2026-12-19. Ron's request: screens and computers of classic science-fiction films and TV.
v0.2.0 built 2026-12-19 (below). Sibling program: Binnacle (programs/ron/binnacle), the scope screens.

v0.2.0 (2026-12-19)
  Ron on v0.1.0: "didn't come out exactly as I intended ... add back in everything that was cut for the
  sharp font ... more visual complexity ... the buttons and different things to be smooth and antialiased".
  Everything cut cannot fit one chip with smooth edges, so Ron chose two programs: Helm keeps the control
  banks, and the scopes (radar sweeps, ring gauges, dials, clock face, pie charts), graph traces and Mirror
  go to a sibling program, Binnacle, with the same styles and smooth edges.
  What changed:
    Smooth edges: every rounded body, pill, circle and the frames' curved corners (elbow corner and fillet,
      bezel corners) get a coverage ramp. One distance per pixel in eighths of a unit, the largest of
      8 mx + mn, 7 mx + 4 mn and 45 (mx + mn) / 8 (-1.2 % .. +0.8 % of the true distance); signed distance
      sd = distance - ((radius - 1) x 8 + 4) to the outer edge, sd + 8 t to the inner one; coverage
      clamp(4 - s, 0, 8) / 8 with s = sd at 1080 lines and sd / 2 at 720 and SD (so 720p has the SD ramp,
      a little softer than 1080). Two palette reads, the colour in front of the edge and the one behind it:
      luma blended by coverage, chroma from the larger share. Square shapes stay crisp.
    Back from cut 2: the readout panels (elapsed clock, counter, drifting reading, bearing) and the words on
      buttons and label bars. Chroma smoothing back to [1 2 2 2 1] / 8 (luma left sharp).
    Font: the per-pixel stroke font (28 strokes, about 900 cells of compares) is replaced by an original
      5 x 7 bitmap font in block RAM, drawn from the same 3 x 3 node lattice (Latin plus the two alien
      scripts). Crisp at 16 and 32 units; at the large readout sizes (64, 128) the 5 x 7 cells show as blocks.
    Bug fixed: in v0.1.0 the square-cornered styles (radius 0) drew no buttons, lights, meters or bars at
      all; square bodies are now tested directly.
    K6 Camera now steps in 1/16 (was 1/8).
  Fit: pack-only (full-chip synthesis + nextpnr --pack-only, .helm_work/abl/run.sh) 7,310 LC with a
    two-form distance; the three-form distance above brought it to 7,235. Standalone: no read-during-write
    emulation, dupin clean.
  Build (stock LZX, router1), [firmware] seed = 4, every config on seed 4, no fallback:
    HD Analog      76.85 MHz  7,235 LC  26 EBR
    SD Analog      80.55 MHz  7,381 LC  27 EBR
    HD HDMI        78.65 MHz  7,212 LC  26 EBR
    SD HDMI        82.01 MHz  7,261 LC  29 EBR
    HD Dual        74.99 MHz  7,335 LC  27 EBR
    SD Dual        75.63 MHz  7,459 LC  30 EBR
    HD Standalone  83.40 MHz  7,292 LC  26 EBR
    SD Standalone  74.52 MHz  7,422 LC  29 EBR
  Why seed 4: builder seed 1 missed HD Dual (73.85 MHz). Seed 2 missed HD (73.71); seed 3 met timing but put
    the HD HDMI HSYNC at +0.24 ns against the clock (too close); seed 4 meets all 8, HSYNC -0.92 ns (as
    v0.1.0 shipped). HD Dual has the thinnest margin (74.99 MHz).
  Sims (1080p dec 2, 480p): round shapes smooth, readouts and captions drawn, square styles draw their bodies
    (Corners swapped), line styles' rings smooth inside and out.
  To look at on hardware: edge smoothness at 1080 vs 720 / SD; big readout digits (blocky by design of the
    5 x 7 font); HD HDMI bars (chroma [1 2 2 2 1], luma sharp; if bars show, [1 2 1] on luma too).

v0.1.0 notes follow.


What it does
  A whole-screen starship control-room interface, drawn fresh every field: solid bright colours on black,
  rounded-rectangle buttons and pills, circle buttons, slider and LED meters, blinking light grids, scrolling
  rows of words, numbers and hex, colour label bars, all in banks bound by elbow bars, boxes, brackets,
  bezels, header bars, chamfers or hazard stripes, with labelled frames. Text is English words
  or one of two alien scripts in an original thin-stroke font, plain or negative (dark on a lit bar).
  The camera drives the console: every light, button, slider and meter reads the picture at its own place
  on the screen, so the scene shows through as the state of the instruments. P12 pushes every value at once;
  past 80 % (display) the room goes to red alert (the palette flashes to the alert reds).
  All terms on screen are generic (no franchise names).

Controls
  K1 Style, 16 (each its own palette, frames, round or square, solid or line, gap, stroke, instrument mix,
     script, background, labels, blink rate): starship, tactical, sixties, targeting, alien, terminal,
     glass, engineering, fleet, neon, mainframe, medical, sonar, cockpit, synth, hunter.
  K2 Layout, 64 per style (the guillotine splitter's seed).
  K3 Density: few big panels and big instruments .. many small ones (split chance, panel size cap, pitches).
  K4 Colour: 1 = the style's own palette, then the other 15.
  K5 Motion: blink, scroll and LFO speed, 1/4 x .. 4 x (1 x at the middle).
  K6 Camera: camera strength on every value, default 100 %.
  S7 Script Native / Swapped (Latin <-> alien; seven-segment digits in the styles that use them)
  S8 Fill Native / Inverse (solid <-> line controls)
  S9 Labels On / Off (the frames' labels; a few styles have none)
  S10 Corners Native / Swapped (square styles go round: pills and circles; round styles go square)
  S11 Source Video / Osc (Osc: two slow crossing triangle fields)
  P12 Level: every value at once, -100 .. +100 %; past 80 % red alert.
  Presets: Init, Red Alert, Tactical, Alien Console, Mainframe, Sonar Room, Fleet Pills.

  Cut to fit, Ron's choices 2026-12-19:
    first: the Mirror switch (a symmetric console), the round scopes (radar sweep with camera blips, ring
    gauges, dials, a clock face, pie charts) and the graph traces (the first design was about 1.35 chips);
    second, after the first full build packed to 7,924 of 7,680 logic cells: the readout panels (elapsed
    clock, counter, drifting reading, bearing), the words and digits on buttons and label bars (frame labels
    stay) and the chroma smoothing narrowed from [1 2 2 2 1] / 8 to [1 2 1] / 4. The style tables' readout
    slots went to lights, meters, buttons and text rows, a different mix per style.

Engine (processing_delay_clks 36)
  Layout, every vertical blanking: a guillotine splitter (16-bit hash, a stack in block RAM) cuts a 30 x 16
  grid of 64-unit cells (22 x 16 at SD, centred) into at most 32 panels; each gets a kind from the style's
  eight-entry kind table, an orientation, pitches by kind and Density, a variant, a colour and a seed.
  Records to a 32 x 48 table, panel numbers to a 512-cell map.
  Pixel, S1 .. S12: virtual 1080-line units -> cell map -> record (S6) -> panel-local and inner coordinates
  (S7) -> element offsets, text scroll, the frame's fold, the frame label's band and position (S8) -> element cell and frame (S9; the elbow's outer
  corner, its fillet and the bezel corners from three small edge tables, exact against the squared-distance
  tests they replace) -> element halves, corner radius, hash round 1, camera address (S10) -> corner offsets,
  edge flags, bar position, the button-label box (S11) -> hash round 3 (S12).
  One distance per pixel for every rounded body, pill and circle: max(mx, 15/16 mx + 3/8 mn,
  3/4 mx + 11/16 mn) of the corner offsets, within -1.4 .. +1.8 % of the true radius (S12 .. S15).
  The S11 element state (61 bits) crosses S12 .. S19 in a 256 x 64 block-RAM ring, read back into fabric at
  S20.
  Values, S12 .. S20: two triangle LFOs per element (hash-phased), mixed toward the camera cell at the
  element's centre by Camera, a small ripple, P12's offset, clamped to 8 bits; times the bar length for
  meters; lit against the element's threshold; blink by style.
  Text, S13 .. S20: the code (frame label words; rows of words, numbers with live digits, hex) -> a 64 x 8 word table -> the stroke font: the pixel's place in its 16-unit
  character against 28 strokes on a 3 x 3 node lattice (6 half rows, 6 half columns, 8 diagonals, 4 arc
  quadrants of an octagonal ring, period, colon, block, square), each with a width set by size and timing,
  ANDed with the code's 28-bit mask from a 128-word table. Tested per pixel, so the text is crisp at every
  size (16, 32, 64, 128 units) and raster.
  Output, S21 .. S31: element tests (body, inner, fill, cap, segments, warn), each kind's picture, priority
  merge with frames and background (dots, scanlines by level, a dim field), a 512-entry palette (16 palettes x
  4 levels x 8 colours, the luma capped at 756), [1 2 1] / 4 smoothing on U and V, luma left sharp, U / V
  swapped at the output, blanked outside a generated parity-locked avid.
  The row and line parity are read live by the pixel path (the line counter steps 12 clocks after a line's
  last pixel, once it has left S11), not carried down the pipeline.
  Camera: luma (or Osc) through a one-pole filter along the line, two sample lines per 32-unit cell row,
  averaged into a 64 x 32 grid of 32-unit cells, written in horizontal blanking.

Fit
  Standalone yosys probe: first design 6,084 LUT + 4,206 FF -> first cuts -> 4,141 + 3,096 -> waste removed
  (no visible change: precomputed 2 hp - g2 sums, edge flags from one difference, the fill from the cap's
  subtraction, margin sums direct, the row and parity read live) -> 4,065 LUT + 3,031 FF = 7,096, 22 block
  RAMs. The full build then packed to 7,924 LC on HD Analog and did not place: the font and shape tests are
  mostly compares, whose carry chains take a logic cell a bit with no LUT counted. Measured with full-chip
  synthesis + nextpnr --pack-only (.helm_work/abl/run.sh), HD Analog: readouts -360, button / bar captions
  -222, font diagonals -261, font arcs -117, [1 2 1] chroma -95, every stroke test -915. After the second
  cut: 7,183 LC packed. No read-during-write emulation; no doubled-input adders (dupin: none; the first restructure
  had one, 2 x bh - (2 x bh) / 4 on a sign-extended bh, and one where the gap's always-0 low bit merged bh(0)
  with hp(0)).

Build (stock LZX, router1)
  ./build_programs.sh ron helm, builder seed 1 on all 8 configs, no fallback seed needed:
    HD Analog      79.94 MHz  7,214 LC  22 EBR
    SD Analog      80.39 MHz  7,351 LC  23 EBR
    HD HDMI        85.34 MHz  7,214 LC  22 EBR
    SD HDMI        83.54 MHz  7,252 LC  25 EBR
    HD Dual        75.83 MHz  7,334 LC  23 EBR
    SD Dual        74.43 MHz  7,443 LC  26 EBR
    HD Standalone  81.17 MHz  7,266 LC  22 EBR
    SD Standalone  77.51 MHz  7,385 LC  25 EBR
  HD HDMI pin skew at seed 1: HSYNC -0.92 ns (data -2.91 .. -1.79); kept, per the standing rule (sweep only if
  hardware shows lines). The re-route for the reading came out byte-identical to the packed bitstream.
  The build before (after cut 2) missed on three HD configs (HD Analog 73.65, HD Dual 74.23, HD Standalone
  71.88 MHz), all on one path: the frame label's band, offset and length tests chained in S9 (4.4 - 4.8 ns of
  logic, 8 - 9 ns of routing). The band, the position along the label and its length now come from S8; S9
  keeps a sign test and a 4-bit compare. Two label bugs went with it: the header bar's label was counted
  from the wrong end (its glyphs mirrored), and a 128-unit header panel got a 14-character label (a wrapped
  subtraction); it now reads left to right and a 128-unit panel gets 2 characters.

Sims: none (built straight to hardware, per the standing rule).

To look at on hardware
  Text crispness: luma is NOT smoothed (Ron asked for crisp futuristic text); chroma has [1 2 1] / 4.
  If HD HDMI shows the thick bright bars, the fix is [1 2 1] on luma too (softer text).
  SD: the layout grid is 22 x 16 cells (22 columns instead of 30 at 4:3, the same panel shapes); 16-unit text
  is 7 lines tall at 480 lines (strokes widened for SD so it stays legible); 720p matches 1080p scaled.
  Whether the camera reads well through the instruments with K6 at 100 % on ordinary footage.
  Red alert: P12 past 80 % flashes the palette every 16 fields.
