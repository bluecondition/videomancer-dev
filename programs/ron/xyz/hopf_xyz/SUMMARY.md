# Hopf XYZ

Tenbit Hopf for an X-Y monitor: the rings of the Hopf fibration as strokes of the beam. How to connect it: see
[the set's README](../README.md).

**v0.1.0 built 2026-12-23, all eight configs.** Flash `out/rev_b/ron/xyz/hopf_xyz.vmprog`. Simulated only: not yet
seen on a monitor.

## What it draws

The same scene as Tenbit Hopf (same engine, same constants): up to 85 rings, each a circle in space, all linked with
one another, turning in four dimensions. Every video line the beam draws one arc of one ring as a true ellipse, with
the level falling off with depth. Strokes join where one fades out while the next fades in on the same place.

The defaults are the look Ron dialled in on Tenbit Hopf (Meridian, Flow on, View and Turn at the top).

## Controls

| Control | Name | What it does |
|---|---|---|
| K1 | Mode | Torus / Nested / Fibonacci / Meridian (default) / Spiral / Figure-8 / Links / Villarceau: where on the sphere the rings come from |
| K2 | Fibers | 24 .. 85 rings |
| K3 | Spread | how far apart the rings' points lie on the sphere |
| K4 | Tube | thickness: the ring is wound round a tube |
| K5 | View | the height the scene is seen from |
| K6 | Camera | how far the picture (or the Osc pattern) shows as light along the rings |
| S7 | Jacks | X Y Z / Z Y X: swaps the R and B jacks |
| S8 | Band | Rings / Ribbons (rings in close pairs) |
| S9 | Comet | bright heads with tails run round the rings |
| S10 | Flow | the rings' points wander over the sphere |
| S11 | Source | Video / Osc |
| P12 | Turn | the turn in the fourth dimension: rings swell, pass through one another and turn inside out |

Presets: Init, Nested, Eye, Comets, Horn, Villarceau, Ribbons, Fibonacci.

Tenbit Hopf's Colour has no meaning with one beam colour; its S7 became Jacks.

## Engine

- Tenbit Hopf's microcoded engine and ring sequencer, once a field, on the vertical blanking.
- A ring's stroke runs on two multiplier-free oscillators (a quarter turn apart), so X and Y are exact ellipses at one
  step a clock.
- The camera is stored as 128 x 64 samples of 4 bits (green only) and read back at the beam's place as its level.
- The beam is moved to the next arc only while the output is blanked.

## Build

| Config | Post-route Fmax | LC | RAM |
|---|---|---|---|
| HD Analog | 81.21 MHz | 5377 | 23 |
| SD Analog | 82.70 MHz | 5409 | 23 |
| HD HDMI | 84.43 MHz | 5371 | 23 |
| SD HDMI | 86.42 MHz | 5421 | 23 |
| HD Dual | 79.90 MHz | 5434 | 24 |
| SD Dual | 76.65 MHz | 5463 | 24 |
| HD Standalone | 81.08 MHz | 5504 | 23 |
| SD Standalone | 81.68 MHz | 5485 | 23 |

Stock build, default seed. HD needs 74.25 MHz, SD 27 MHz.

The build takes 70 - 85 s a config. An earlier build spent 360 s on the first one: the output matrix had two LUTs with
the same net on two pins, which router1 cannot settle. See `xgl_out_matrix.vhd` in the README.

## Checked in simulation (netlist of the HD Analog config, beam and encoder modelled in Python)

- All eight modes, the camera, Osc, S7 the other way round, Flow and Comet.
- 720p60, 1080i60, NTSC and PAL. Light runs from clock 260 to 1119 of 1280 at 720p, 220 to 1883 of 1920 at 1080i, and
  up to 598 of 720 at SD. No light while the beam jumps at HD.
- The HD HDMI netlist with hsync captured a clock late and early: X and Z stay in place (an earlier source state).

## Not checked

- Any real monitor or scope. NTSC lines came out rougher than HD ones in the model (8-bit steps at a slow clock).
- Which way round X and Z leave the Dual configs' analog output. S7 puts it right if it is wrong.
