# Tenbit (started 2026-11-25)

Ten digital generators, each built on one thing only a computer can do to a video signal, pushed as far as the
Videomancer's FPGA carries it at full HD pixel rate. K1 is an 8-way Mode selector, S7-S10 are four look flips
that multiply, K6 is the camera strength, S11 the Source (Video / Osc), P12 the control a performer would ride.
The brief and the acceptance bar are in [TENBIT.md](TENBIT.md).

Flash from `out/rev_b/ron/tenbit/<name>.vmprog`; rebuild one with `./build_set.sh tenbit <name>`.

## Index

| # | Program | The machine | P12 headline | Status |
|---|---------|-------------|--------------|--------|
| 1 | [dendrite](dendrite/) | Julia set: z^2 + c iterated per pixel, drawn by orbit traps and binary decomposition. Filaments that morph as the constant moves | Morph | v0.1.1 built 2026-11-29, router2 seed 1 all configs, HD 78.5-81.7 MHz, 7,245 LC (94 %), 24 EBR; model = RTL (0 px: 720p, 1080p, 480i, 1080i, Lace, Biomorph, Cells / Rays Enamel); engine at half horizontal rate (960 samples) and line pairs on progressive (540 / 360 rows); camera = c bend + band light; not flashed; HD HDMI re-placed router1 seed 40 (HSYNC +1.76 ns, 87.8 MHz), HD Analog / HD Dual router1 s4 (84.7 / 85.4 MHz) |
| 2 | [tomogram](tomogram/) | A 3D fold fractal (the Menger sponge family) cut by a moving plane. Crystalline lace that opens and closes | Depth | v0.1.0 built 2026-11-26, router1 seed 1 all configs, HD 83.6-84.9 MHz, 6,621 LC (86 %), 26 EBR; model = RTL (0 px: 720p, motion, switches, P12 / K1 ends, 480i, 1080i, 1080p); not flashed; HD HDMI re-placed router1 seed 36 (HSYNC +2.03 ns) |
| 3 | [hilbert](hilbert/) | Space-filling curves from a digit-by-digit state machine. One endless line as a maze, colour running along it | Order | v0.1.1 built 2026-11-28, ROUTER1 seed 1 all configs (router2 stalled on SD Analog), HD 85.1-88.7 MHz, 7,209 LC (94 %), 16 EBR; model = RTL (0 px: 720p, 1080p, switches, P12 ends, four Modes); camera = one-line halftone (weight + brightness); not flashed; HD HDMI re-placed router2 seed 26 (HSYNC +1.95 ns, 85.3 MHz) |
| 4 | [automaton](automaton/) | One-dimensional cellular automata, one generation per row, scrolling forever | Seeds | v0.1.1 built 2026-11-29, router1 seed 1 all configs, HD 91.2-95.5 MHz, 6,955 LC (91 %), 20 EBR; model = RTL (0 px: 720p, 1080p, 480i, Mirror, Traffic + Contour, Cyclic + switches, K5 + P12 100 %); camera = per-cell halftone; cut: per-pixel camera tone ramp, K5 age breathing; not flashed; HD HDMI placement in the pin-skew window (HSYNC +1.23 ns) |
| 5 | [worldline](worldline/) | The wave equation stepped down the screen: pulses crossing and reflecting, the camera as the medium | Sources | v0.1.0 built 2026-11-26, router1 seed 1 all configs, HD 75.1-79.2 MHz, 7,040 LC (92 %), 22 EBR; model = RTL (0 px: 720p, 1080p, switches, P12 0 / 100 %, Modes, 480i, 1080i); P12 = 1-16 emitters; camera = medium speed + gain (reads as a silhouette); not flashed; HD HDMI re-placed router2 seed 66 (HSYNC +1.07 ns, the only window seed of 310), HD Analog router1 s8 (80.8 MHz), HD Dual router1 s13 (83.4 MHz) |
| 6 | [crystallite](crystallite/) | Nearest-point search (Voronoi): shards, cracks, facets; the camera as stained glass | Shatter | v0.1.1 built 2026-11-29, router2 seed 1 (HD HDMI / HD Analog / HD Dual re-placed router1 s26 / s3 / s2: 84.4 / 83.2 / 93.7 MHz), 7,241 LC (94 %), 23 EBR; model = RTL (0 px: default, K6 50 % + Offset + Halo); 2x2 search window; not flashed; HD HDMI re-placed router1 seed 26 (HSYNC +1.73 ns) |
| 7 | tesseract | Four-dimensional polytopes as HD vector wireframe, with parity-filled facets | 4D Turn | not built |
| 8 | [poincare](poincare/) | Hyperbolic tilings by iterated reflection: tiles shrinking to infinity at the rim of the disc | Travel | v0.1.0 built 2026-11-26, router2 (HD Dual + SD HDMI seed 2, the rest seed 1), HD 77.5-83.6 MHz, 7,144 LC (93 %), 22 EBR; model = RTL (0 px: 720p, 1080p, 480i, 1080i, motion); 6 fold rounds; not flashed; HD HDMI placement in the pin-skew window (HSYNC +1.73 ns) |
| 9 | encoder | Polar data rings: Gray code, counters, barcodes and verniers, every ring turning at its own rate | Density | not built |
| 10 | greeble | Recursive hull panelling on a corridor in perspective: detail at six scales, lit by the camera | Detail | not built |
