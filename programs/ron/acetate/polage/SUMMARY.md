Polage v0.1.0 (Acetate, concept round 23) -- built 8/8 at seed 3, timing-closed; RTL = integer model bit for bit (720p default frame:
0 of 921,600 pixels differ)

WHAT IT DRAWS
Polage, the art of clear cellophane tape between two polarisers. Nine wide strips of tape a side (and their mirror
images) lie across the screen at the page's angles; wherever they overlap the film is thicker, and every pane shows
the interference colour of its total thickness (the Michel-Levy chart, one phase a channel at 640 / 545 / 450 nm,
sin^2 ^ 0.9): with the filters crossed the bare glass is black, one layer steel blue to cream, two amber and brown,
three and more violet, blue and green. Each strip sways about its centre and slides across itself on its own slow
clock (0.06 .. 0.16 turn over 40 .. 160 s, 60 .. 180 px over 50 .. 200 s), so the panes open, close and change
colour as the overlaps move. Keylines (Leaded) at every pane edge. Power-up is the page's hero still, strip for strip.
The strips are drawn by Soliton's film engine: each strip is two lanes (its two long edges, ending where its centre
line leaves a box 400 px outside the picture), a closed quad of film in the winding-fill cell buffer; the cells carry
three phase counts instead of film colours, and the colour table turns the summed phase into the pane's colour.

CONTROLS
| Control       | What it does                                                                                | Default        |
|---------------|---------------------------------------------------------------------------------------------|----------------|
| K1 Strips     | 4 .. 16 strips a side, real-valued: the next strip grows in from zero width (glided)        | 426 (9)        |
| K2 Width      | every strip's width x 0.3 .. 1.7 (glided)                                                   | 512 (1.0)      |
| K3 Lay        | blended lays: 0 Fan (every strip through one point 250 px below the picture), 512 Lattice   | 1023 (Scatter) |
|               | (parallel bands at 60 deg, the whole family swinging +-22 deg over 90 s: diamonds with the  |                |
|               | mirror), 1023 Scatter (the page's strips) (glided)                                          |                |
| K4 Tape       | the tape's thickness x 0.5 .. 2.5 (expo): thin = greys, cream, amber; thick = blue, green,  | 440 (1.0)      |
|               | pink (glided; continuous, not the set's six-zone Colour knob)                               |                |
| K5 Speed      | the sway and slide x 0.2 .. 4 (expo)                                                        | 512 (1 x)      |
| K6 Camera     | how far the picture's light turns the strips (odd one way, even the other: they scissor)    | 1023 (100 %)   |
| S7 Glide      | On eases K1 .. K4 and P12 (1/16 of the gap a field, 1/8 at 24-30 Hz); Off = no easing        | On             |
| S8 Layers     | Add / Cancel (every other strip laid across the grain: its thickness subtracts, so an odd   | Add            |
|               | and an even strip crossing fall back toward black)                                          |                |
| S9 Filters    | Parallel (bare glass white, every colour its opposite) / Crossed (bare glass black)         | Crossed        |
| S10 Edge      | Clean / Leaded (a dark keyline on every pane edge)                                          | Leaded         |
| S11 Source    | Video (the camera turns the strips) / Osc (K6 x a 20-s wave)                                | Video          |
| P12 THICKNESS | a compensator plate under everything, 0 .. 560 nm: the strips stay, every pane moves along  | 0              |
|               | the chart; 100 % = one order on, the bare glass deep violet (glided)                        |                |

CAMERA
Bouquet's / Soliton's measure, unchanged: per field the share of the picture's light in the outer half (32 px x 16
line grid, threshold tracking the median) gives AL = 1.5 rad x K6 x (share - 0.5), clipped to +-0.6 rad, eased 1/8 a
field; every strip's angle gets (-1)^k x 0.05 turn x AL / 0.4 rad. camera.png (model, 5 s in): sw -1 / 0 / +1, the
strips scissor 18 deg either way, every pane changes shape. Black input = sw 0 = the default picture.

ENGINE
- Vector engine (polage_ve.vhd = Soliton's, unchanged; microcode assembled and emulated bit for bit by polage.py):
  270 code words, 54 scalars, 26 table words. Per field: glides of K1 .. K4 and P12, nf, the lay weights, K4's
  thickness (33-entry table, interpolated), K5's rate (17 entries), the plate's three phase bytes (OUT 1 .. 3),
  camera / Osc; then per lane: the blended angle and centre, the sway and slide, the slab clip (4 divides), the two
  ends in real px, the slopes (divide + float), the film word (nm x ts x 256 / lambda per channel, signed byte,
  negated per strip by S8 Cancel, 0 on odd lanes and strips not grown in), then the phases advance. Geometry pass
  1,222 clocks; whole field ~21 k clocks.
- Line engine (polage.vhd): Soliton's Fan slots, word layout and evaluator kept, 24-clock windows, lane 31 first
  then 0 .. 30; the spine's pin slot removed; only the strips' edges carry film (rods and beads W = 0). Armature's
  first-line fix (the zone branch yields to the first line's avid rise).
- Pixel path: cell sums mod 1024 per channel; + the plate (3 x 8-bit adds); the 256-entry colour table T =
  1023 (1 - sin^2(pi s / 256)^0.9), Parallel T / Crossed 1023 - T; Soliton's sky tint, >= 960 wrap and black flag
  removed; matrix, keyer (Leaded), [1 2 1] Y/U/V smoothing, luma 13/16, blanking gate, latency 20 in every mode,
  own parity-locked avid.

RTL CHECKS (GHDL image tester on the final sources; the integer model imodel.py is the reference)
- 720p60 decimation 1, black input, TOML defaults (rtl_default.png): 0 of 921,600 px differ. 5 fields later
  (motion, 21,318 px moved): 0 px. S8 Cancel + P12 50 %: 0 px. S9 Parallel + S10 Clean: 0 px.
- 1080p29.97 decimation 1 (hd_default.png; 100 % crops hd_crop_centre.png, hd_crop_outer.png): 0 px.
- NTSC decimation 1: both fields 0 px (the model's fields 4 and 5).
- Per-field engine (vetb, RTL VE against the emulator): 0 shape-table mismatches and equal plate words in 6 runs
  (defaults; Cancel + P12 700; Osc + NTSC; camera counts + 1080i + S7 off; knob extremes both ways incl. Fan,
  Lattice, P12 1023).
- Model against the page: power-up = r23_polage_a strip for strip; P12 at 180 nm = r23_polage_c pane for pane.

STATUS
- Stock LZX build (router1, 8 configs) with [firmware] seed = 3 on every config (each finished in 53-68 s, so no
  300-s fallback). Seed 1 (the first build) missed HD HDMI at 74.00 MHz on a routing-bound path inside the
  untouched vector engine (2.66 ns logic / 10.86 ns routing); single-config reroutes of the same netlist gave seed 2
  83.35 MHz (HSYNC -0.02 ns of the clock) and seed 3 78.41 MHz (HSYNC +0.70 ns), so seed 3; one rebuild, no
  restructure:
    HD Analog 81.03 MHz   SD Analog 77.14   HD HDMI 78.41   SD HDMI 80.04
    HD Dual   77.56       SD Dual   80.61   HD Standalone 81.21   SD Standalone 83.40
  LC 6,507 HD Analog / 6,512 HD HDMI / 6,625 HD Dual / 6,453 HD Standalone (SD Dual 6,744, the most);
  EBR 24 on HD Analog (SD Dual 28). vmprog: out/rev_b/ron/acetate/polage.vmprog. iceunpack OK on all 8.
  HD HDMI pin skew at seed 3 (tools/hdmi_pin_skew.py): HSYNC +0.70 ns, data -2.36 .. -0.88 (seed 1 was +0.34).
  Rebuild: ./build_set.sh acetate polage
- Fit probe before any image sim (pack-only, HD Analog): 6,507 LC, 24 EBR (gate 7,150 / 26). EBR: cell buffer 8,
  colour tables 2, keyer line 1, VE register file 3, microcode/scalars 4, CRAM 2, shape table 4. No restructure.
- dupin 0 duplicate-input cells; emulate_transparency 0; scan.py 0 files, 0 sites; TOML pre-check OK (12
  parameters, 8 presets: Init, Parallel, Lattice, Fan, Thick Tape, Violet Plate, Cancel, Wide Panes).

CUT / DEVIATIONS
- Phase counts are 256 a wavelength, not the spec's 512: the deposits are signed 8-bit channels and 200 nm of blue is
  228 counts at 512 (overflows). Same colours; P12's plate likewise (3 x 8-bit adds).
- One table serves both filters, so Parallel shows 1 - s2^0.9 where the page drew (1 - s2)^0.9 (mid-tones up to ~7 %
  darker in Parallel).
- Glide eases K1 and K3 as well as K2, K4, P12 (pot noise would flicker the grow-in and the lay blend).
- S9's labels are Parallel / Crossed (bit 1 = Crossed = the set's Light position, as the spec asks for the ground).
- Keylines are Soliton's keyer: ~2 px dark ink at 720p (the page's are thinner); the cells are 2 px wide, so
  near-vertical edges step in 2-px stairs.
- The last 2-px column at each edge shows bare glass (+ the plate): a film running off the right edge closes there.
- Nothing from the spec's cut order was needed.

SD / 720p
Same picture from virtual 1080-line coordinates. 720p is identical; SD shows the 4:3 middle of the layout (the
outer ends of the strips are off-screen, as the page said).

ON HARDWARE (what to watch)
- Colour: the 13/16 luma and the matrix make the page's pale panes (cream, ice blue) greyer and darker on the
  screen than on the page; judge the chart's steel blue / amber / violet order on HDMI.
- Long near-horizontal edges: the slope float's ~1/1024 relative error can put a far end 2-3 px off its true line;
  watch for a pane edge that ticks by a pixel as it moves.
- Nearly parallel strips make long thin slivers that shimmer as they open (spec's known limit); K5 low is the cure.
- With many strips (K1 high) and thick tape (K4 high) the colours stay loud: three spectral lines never wash to
  white the way real high orders do.
- The Fan (K3 0) piles every strip at the bottom centre: a patch of many small loud panes there.
- SD line pass: 32 windows x 24 + drain ends ~823 of NTSC's 858 clocks.
