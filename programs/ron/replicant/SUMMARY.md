REPLICANT (programs/ron root)
v0.1.2 (2027-01-02): named settings.
  K4 Board has 6 named settings (Own, Spectrum, Ember, Ice, Acid, Violet) instead of numbers; it starts on Own as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.1's, repacked (compared, identical).
v0.1.0 built 2026-12-22. Concept round 24.

v0.1.1: the first and last pixel of every line are as light as their neighbours. The output's [1 2 1] took black from outside the picture,
which made the outermost column on each side a quarter too dark; now the edge pixel is its own neighbour (p_out). Nothing else in the picture
changes: 0.1.0 and 0.1.1 compared in simulation, three presets at 720p60 and 480i, no other pixel differs.
Build of 0.1.1 (stock LZX, seed 8; 0.1.0 had seed 2. On it the HD HDMI input catches HSYNC, DE and the colour pins most nearly as 0.1.0 did). Everything further down is of the versions before.
  config           Fmax MHz   LC     RAM
  HD Analog         91.28      6,508  26
  HD HDMI           92.28      6,496  26
  HD Dual           89.23      6,613  27
  HD Standalone     94.01      6,399  26
  SD Analog         85.95      6,653  27
  SD HDMI           88.84      6,542  29
  SD Dual           89.01      6,734  30
  SD Standalone     81.91      6,542  29
  HD HDMI HSYNC pin skew -0.40 ns (good is above about -1.1).

What it does
  The picture rewired as a circuit. One stored line: every pixel takes trace number, distance run and colour from the
  line above, k pixels to the left or right, k following the contours of a slow 80 x 45 plan of the picture's light.
  Outlines become bundles of traces at clean angles, calm areas flat plates. No frame memory for the picture itself;
  only the plan carries over from field to field.

Controls
  K1 Trace    pitch 4 .. 30 px at 1080 (default 40 %, 9 px); a turn slides it 1/32 .. 1/8 px a field
  K2 Run      90 .. 1100 lines between two heads of a column (default 61 %)
  K3 Follow   straight down .. every contour (default 52 %)
  K4 Board    1 Own, 2 Spectrum, 3 Ember, 4 Ice, 5 Acid, 6 Violet
  K5 Speed    the pulses (default 25 %; 0 stands still)
  K6 Camera   camera strength (default 100 %)
  S7 Pulses, S8 Heads Plain / Vias, S9 Gap Fine / Deep, S10 Invert, S11 Source Video / Osc
  P12 Machine the leak of the picture into the traces: 0 % etched picture .. 100 % flat plates (default 85 %)
  Presets: Init, Mainframe, Green Board, Negative, Etched, Big Plates (the page's).

Engine (one latency in every mode: processing_delay_clks 36). Stage list in the .vhd header.
  - k = round(|T| / ty), 0 .. 9, four compare-and-subtract stages; T and ty walk along a bilinear plan.
  - The write base of the trace and colour stores moves back 16 words a line, so no write meets a read.
  - Interlaced timings step 2 k. Where k rises by one, x - 2k steps back a pixel and doubles every edge (whole plates
    filled with grooves in the first 480i / 1080i pictures); the address now waits until x - 2k has caught up.
  - Leak rounding is the bit-reversed line number, the same for a whole line, so plates stay clean.
  - Light past full scale washes the colour out (the page clips R, G and B).
  - The plan moves only when a cell is more than 8 of 256 off, then 1/16 of the way a field.

Block RAM (26 on HD Analog, no emulated transparency): syncs 1, plan 8, sums 1, row 1, traces 8, colour 5,
  near flags 1, colour sets 1.

Size: first draft 7,289 cells on HD Analog, over the 7,000 gate; the one restructure (shorter pipe, one glide unit, one
  chroma multiplier) gave 6,411.

Build (stock LZX flow, router1, [firmware] seed 2 on every config, no fallback)
  config          Fmax (routed)   LC            block RAM
  HD Analog       91.17 MHz       6505 (85 %)   26
  HD HDMI         93.40 MHz       6500          26
  HD Dual         83.74 MHz       6611          27
  HD Standalone   91.17 MHz       6396          26
  SD Analog       89.23 MHz       6638          27
  SD HDMI         92.82 MHz       6547          29
  SD Dual         93.37 MHz       6733 (88 %)   30
  SD Standalone   84.28 MHz       6535          29
  Seed 1 also met timing (HD 77.81 .. 91.17) but read HD HDMI HSYNC -1.28 ns and stalled HD Standalone once.
  HD HDMI pin-skew reading at seed 2: HSYNC -0.70 ns, data -3.87 .. -2.16.

Verification (netlist simulator with real timings; no separate integer model, no GHDL image sim)
  All seven stills at the same preset and scene; every control at 0 / 50 / 100 %; 1080p, 720p, 1080i, 480i, 576i, 480p;
  a walking figure; a live turn of K1; a cut; 480i with wandering line length. Never a wrong width or sync slip.
  Flicker, still scene with camera noise, 80 fields in, share of the picture changing by more than 0.12 / 0.30 a field:
  pulses off 0.00 / 0.00 %; on 0.28 .. 0.55 / 0.16 .. 0.22 % (the moving light). In the first ~1 s after load 3 .. 7 %,
  while the automatic level settles.

Differences from the concept page
  - Traces lie differently (another hash, columns laid out from the middle), same density.
  - Vias stand upright; the page sheared them along the trace.
  - Big Plates is about 10 % darker, the boards 4 - 8 %; Init and Etched within 2 %.
  - Pulses run on about half the narrow traces, at four speeds; a pulse can show a one-line tip where a trace widens.
  - Osc is the round's shared Osc, not the page's blobs.
  - The lower half of Machine changes little (the page's own law).

Resolution
  Same layout at every size. SD: grooves are one pixel, traces at least 3 px, vias shrink to a bright head with a dot or
  none, the 4:3 middle of the scene's shapes. Interlaced: both fields draw the same lines (2-line steps on slants).

Not yet known (needs hardware)
  - How calm the jumps of the routing feel when the subject moves.
  - Whether crisp grooves and pulses in motion bar on HD HDMI ([1 2 1] and white 767 are built in).
  - Real camera noise against the plan's hold; hues.
  All seven page pictures and the walking figure were rendered again from the final source (2026-12-22); the control
  sheet and the sizes sheet are from just before the last change (the boards' colour index).
