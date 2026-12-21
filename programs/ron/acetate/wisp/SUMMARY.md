Wisp v0.1.0 (Acetate, concept round 23) -- built 8/8 at seed 1, timing-closed; RTL = integer model bit for bit (720p default frame:
0 of 921,600 pixels differ; seven sims, all 0)

WHAT IT DRAWS
Plumes of coloured smoke on black: up to seven (the centre one plus three mirrored pairs), each a sheet seen
edge-on and drawn as 96 strands (lines of constant place on the sheet) with film between neighbouring strands.
The film's density is mass / gap, capped at 0.75 decades, so where the sheet is stretched it is faint, where it is
squeezed it is bright, and where it doubles over the layers add: each plume leaves its source at the bottom as a
smooth column, widens (0.55 + 1.9 h^1.3) and, from P12's onset up, four travelling waves (620 / 260 / 120 / 60 px)
fold it into veils with bright seams along every fold. Each plume sways on its own slow clock and the waves drift
up through it. Light blend adds the films as coloured light on black (Light = 1 - 10^-d); Gel filters warm paper.
The left half is the right half's mirror image (Soliton's folded cells). Power-up is the hero: Incense colours
(amber centre, magenta, teal, blue pairs), seven plumes, Turbulence 83 %.

CONTROLS
| Control       | What it does                                                                               | Default        |
|---------------|--------------------------------------------------------------------------------------------|----------------|
| K1 Plumes     | 1 .. 7 (centre; one pair; centre + pair; two pairs; ... all); a plume fades in / out over   | 7              |
|               | ~1 s, never pops (label-index default decode, 7 zones, ends included)                      |                |
| K2 Width      | the sheets' width 0.35 .. 1.6 x (expo through 1 x at 50 %); mass follows width^0.5, so     | 50 %           |
|               | narrow sheets are threads and wide ones pale veils (glided)                                 |                |
| K3 Sway       | 0 .. 340 px of slow sideways sway, growing with height (h^1.4) (glided)                    | 170 px (50 %)  |
| K4 Colour     | Incense (the hero) / Dusk / Garden / Ember / Ice / Prism (6 zones, ends included)           | Incense        |
| K5 Rise       | how fast the waves climb and the plumes sway: 0.2 .. 1 .. 4 x (expo; 1 x = half the page    | 50 %           |
|               | model's rate, for calm)                                                                     |                |
| K6 Camera     | how far the picture's light leans the plumes (150 px x sw x h^1.4); Osc: a 20-s lean        | 100 %          |
| S7 Glide      | On eases K2, K3 and P12 (1/16 of the gap a field); Off = none                               | On             |
| S8 Way        | Rising (sources at the bottom) / Falling (at the top: ink falling through water)           | Rising         |
| S9 Blend      | Gel (films filter warm paper) / Light (coloured light on black)                            | Light          |
| S10 Edge      | Clean / Leaded (a dark lead line along each sheet's two rims: stained glass)              | Clean          |
| S11 Source    | Video (the camera leans) / Osc (a slow sine leans them, depth K6)                           | Video          |
| P12 Turbulence| where the folding starts: 0 % smooth columns to the top (the waves at a 10 % floor, a      | 83 % (852)     |
|               | gentle waver); 100 % folded veils from the source up with the waves x 1.2. onset = 1.1 -   |                |
|               | 1.2 P12 (glided)                                                                            |                |

CAMERA
Bouquet's / Soliton's measure, unchanged: per field the share of the picture's light in the outer half (32 px x 16
line grid, threshold tracking the median) gives sw = (share - 1/2) x 3.75 x K6, clipped to +-1.5, eased 1/8 a field;
every plume leans 150 px x sw x h^1.4 (light in the outer half leans the tops outward, light in the middle pulls
them in). The page said "movement in the picture is a draught": the engine's one camera value is the light's
balance, not motion. camera.png: sw -1 / 0 / +1, 5 s in. Black input = sw 0 = the default picture.

ENGINE (new front end on Soliton's back end; Soliton's vector engine and line evaluator removed)
- Field engine (wisp.py assembles and emulates it bit for bit): a 16-bit multi-cycle machine, 251 instructions,
  145 registers, 256 x 16 register file (two EBR copies), 512 x 16 table ROM, a radix-4 Booth multiplier and a
  serial divider. FIELD at the vblank zone (knobs, glides, camera, clocks, per-field constants, K1 fades: 2,055-2,082
  clocks with row 0), then ROW at every source avid rise for the row two below (583 clocks at most): per row the
  four waves' amplitude and phase, per plume the phase step, place step, centre (+ sway + lean) and the log gain.
- Strand line engine: per row a 12-clock prologue, per plume a 12-clock load and 4N strand clocks (one wave a clock:
  quarter-sine ROM + interpolation, a 12 x 12 product, one's-complement sum), a 4-clock flush. N = 96 at 1080p /
  1080i, 72 at 720p, 40 at SD.
- Film path per strand: Q2 x -> gap to the last strand -> 64 log2 gap -> density (capped), fade, colour (log) ->
  exp table per channel -> signed by the gap -> the deposit q_j - q_{j-1} into Soliton's folded 2-px cells (10-bit
  channels + a lead bit). Pixel path: Soliton's running sums (both halves), Light / Gel exp tables, no clamp (the
  film never goes negative), lead ink; [1 2 1] Y/U/V, luma 13/16, blanking gate, latency 20 in every mode, own avid.
- Cell sums: 200 counts a decade; a 60-s census at 1080p (1 field in 8) never reached 1024 (wrap): max 694 at the
  defaults, 953 at P12 100 % + Width 100 % + 7 plumes; never negative.

RTL CHECKS (GHDL image tester on the final sources, through a sim-only copy with a passive monitor process;
integer model imodel.py the reference; whole frames from row 0)
- 720p60 dec 1, black input, TOML defaults (rtl_default.png): 0 of 921,600 px differ (model field 3).
- The same 5 fields later (motion): 0 px. Falling + Gel + Leaded: 0 px. P12 0 % with K1 at 3 plumes (a position,
  not an index) and Sway 100 %: 0 px. P12 100 % with Width 100 % and K4 Prism (1023, the end zone): 0 px.
- 1080p29.97 dec 1 (hd_default.png; 100 % crops hd_crop_centre.png, hd_crop_outer.png): 0 of 2,073,600 px.
- NTSC dec 1: the two captured fields are model fields 5 and 6, 0 px each.
- Row budget (monitor, kick at the avid rise -> the row's last deposit request; the cell write lands ~8 clocks
  later; the bank flips at the next avid rise):
    1080p: 1,627 clocks of the tester's 1,984-clock line (357 spare); real line 2,200 (573 spare)
    720p:  1,243 of 1,344 (101 spare); real 1,650 (407 spare)
    NTSC:    731 of   784 ( 53 spare); real 858 (127 spare)
  no line-engine or field-engine overruns in any sim.

STATUS
- Stock LZX build (router1, 8 configs, build_queue.sh), seed 1 on every config (no [firmware] seed; every config
  finished in 44-61 s, so no 300-s fallback), one restructure (fit, below), none for timing:
    HD Analog 87.17 MHz   SD Analog 87.40   HD HDMI 94.32   SD HDMI 76.13
    HD Dual   78.00       SD Dual   79.56   HD Standalone 83.06   SD Standalone 80.66
  LC 6,815 HD Analog / 6,809 HD HDMI / 6,934 HD Dual / 6,771 HD Standalone (SD Dual 7,053, the most);
  EBR 22 on HD Analog (SD Dual 26). vmprog: out/rev_b/ron/acetate/wisp.vmprog. iceunpack OK on all 8.
  Rebuild: ./build_set.sh acetate wisp
- FIT GATE (pack-only, HD Analog, before any image sim): first 7,150 LC / 22 EBR (over the spec's 7,000), dupin
  flagged the multiplier's 3A self-add; after THE restructure (Booth multiplier, no FE barrels, 2:1 muxes for the
  strand count's shifts, the Q2 round folded into the centres, one shared film negator): 6,815 LC / 22 EBR.
  EBR: cell buffer 8, pixel exp tables 2, FE program 2, FE register file 2, FE table 2, row RAM 1, sine 2, strand
  ROM (profile + log) 1, colour ROM 1, exp ROM 1.
- dupin 0 duplicate-input cells; emulate_transparency 0; scan.py 0 files, 0 sites; TOML pre-check OK (12
  parameters, 7 presets: Init, Incense, Ink, Veils, Threads, Wide Sheets, Lead Glass; Ink, Wide Sheets and Lead
  Glass in Gel).

CUT / DEVIATIONS
- 720p draws 72 strands a plume, not 80: 80 does not fit the tester's 1,344-clock 720p line (it would fit the real
  1,650). Plumes look the same; the strands are a little coarser.
- K5's 1 x is half the page model's rate (an 8-s strip at the model's rate looked busy; the CALM rule).
- Density scale 200 counts a decade (Soliton 256) so no cell sum wraps at any setting; the >= 960 -> 0 clamp of
  Soliton's pixel path is gone (the film is never negative).
- Leaded marks the sheets' two rims (each plume's first and last strand), not every strand ("threads", noise) or
  the cap hits ("seams", dotted): out/lead3.png.
- K4 set 0 is the hero's Incense; round 19's Neon is displaced.
- Soliton's hash keyline and its line RAM are gone (in continuous smoke it would mark everything).
- No fourth-wave or strand cuts at SD beyond the spec's N = 40; nothing on the CUT ORDER was needed.

SD / 720p
Same picture from virtual 1080-line coordinates. 720p is 1080p at 2/3 scale with 72 strands a plume. SD: the plumes
sit at 0.75 x their HD spacing (all seven stay on the 4:3 screen), 40 strands a plume, so the folds are a little
coarser; 2-px cells everywhere (a seam is one or two cells wide).

HOW IT DIFFERS FROM THE PAGE'S HERO STILL (cmp_final.png)
The hero's plumes are separate tall columns that lean and fold mostly in the top third, each pair drawn
independently; ours is mirror-symmetric, and at power-up the amber centre plume opens into a wide diamond of
crossing veils from about mid-height, the pairs' veils crossing over it, so the top half is busier and more
X-shaped than the hero's. The colours match (the same four), but the hero's lower columns are more solid and
saturated; ours are a little darker and grainier. At 100 % the sheets show a fine diagonal hatch (strand-to-strand
density ripple) and 2-px stairs on slanted edges, where the hero is smooth.

ON HARDWARE (what to watch)
- NTSC line: the row ends ~127 clocks before the real 858-clock line's end (PAL 864): margin for analog jitter. A
  late row would show as the outermost plume's film missing on some lines.
- Motion should read calm (K5 50 % = half the page model's rate); if it still reads busy, lower K5.
- The fine hatch inside the sheets at HD: if it shimmers in motion, that is the strand-to-strand density ripple.
- K6 on a camera: the lean follows where the light is (felt, not drawn).
- HD HDMI pin skew at seed 1 (tools/hdmi_pin_skew.py, one route of the built netlist): HSYNC +0.49 ns, data -2.78 .. -0.80. No seed was swept.
