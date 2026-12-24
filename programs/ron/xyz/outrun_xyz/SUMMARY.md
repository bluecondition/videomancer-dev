# Outrun XYZ

The flying neon grid of [Outrun](../../kinetic/outrun/) for an X-Y monitor, drawn stroke by stroke by the beam. How to
connect it: see [the set's README](../README.md).

**v0.1.1 built 2026-12-24, all eight configs.** Flash `out/rev_b/ron/xyz/outrun_xyz.vmprog`. Simulated only: not yet
seen on a monitor. v0.1.1 shows the same picture as v0.1.0, about 15 % more often a field: several short strokes now
share a video line.

## What it draws

A mesh of 16 rows and 29 lanes in true 3D that flies toward the viewer over rolling hills; a near hill hides what lies
behind it. Every fourth row goes on to the horizon. A sun of lines stands there, and its lines run down it.

## Controls

| Control | Name | What it does |
|---|---|---|
| K1 | Scale | height of the eye: 6 cells .. 1 cell |
| K2 | Sun | none, outline, then 1 .. 31 lines |
| K3 | Horizon | low .. high |
| K4 | Rate | flight: back .. still in the middle .. forward |
| K5 | Spread | the hills: flat .. half a wave a cell |
| K6 | Camera | the picture lies on the ground: it lights the lines and lifts them |
| S7 | Jacks | X Y Z / Z Y X: swaps the R and B jacks |
| S8 | Field | Linear / Radial: ripples round a point below the horizon |
| S9 | Space | Sky / Tunnel: the ground is drawn a second time as a ceiling |
| S10 | Wave | Smooth / Step: terraces |
| S11 | Source | Video / Osc |
| P12 | Terrain | height of the hills |

Presets: Init, Flatland, Tunnel, Ripple Pool, Terraces, Ranges.

## Engine

`xyb_land.vhd`, shared with Neonscape XYZ; its header describes it. This program's part is `gen/orprog.py`: a microprogram
(421 of 512 words) that works out the vertices once a field, and a table of 49 runs of vertices.

- **Hidden lines:** the rows are drawn from the nearest to the farthest, and the beam itself notes how high it stands in
  each of 128 columns. A row is lit only above all rows before it, a lane only above the nearer of its two rows.
- **Flight:** a row keeps its place in the store while it flies; the walker is told which place is the nearest. Nothing
  is copied, so nothing tears.
- **How often:** the default is drawn 4.6 times a field at 720p, 2.9 times at 1080i, 1.6 times at NTSC.

`land_pkg.vhd` is generated: `.heirloom_work/tools/py programs/ron/xyz/outrun_xyz/gen/orprog.py`.

## Build

| Config | Post-route Fmax | LC | RAM |
|---|---|---|---|
| HD Analog | 91.34 MHz | 6050 | 25 |
| SD Analog | 88.16 MHz | 6074 | 25 |
| HD HDMI | 89.34 MHz | 6059 | 25 |
| SD HDMI | 93.31 MHz | 6088 | 25 |
| HD Dual | 93.86 MHz | 6112 | 26 |
| SD Dual | 92.82 MHz | 6121 | 26 |
| HD Standalone | 74.48 MHz | 6149 | 25 |
| SD Standalone | 80.85 MHz | 6163 | 25 |

Stock build, default seed. HD needs 74.25 MHz, SD 27 MHz.

The narrow figure of HD Standalone is a path in LZX's own sync generator (from the timing number to the line's fixed
borders), not in the program; other seeds give 80 and 84 MHz.

## Checked in simulation (netlist of the HD Analog config, beam and encoder modelled in Python)

- All presets, both ends of every knob, every switch, black, grey and camera input; 720p60, 720p50, 1080i60, NTSC, PAL.
- Light from clock 252 to 1241 of 1280 at 720p, 282 to 1865 of 1920 at 1080i, up to 682 (NTSC) and 683 (PAL) of 720. No
  light while the beam jumps. No flashes in 60 fields at 720p and 90 at NTSC.

## Not checked

- Any real monitor or scope.
- The HD HDMI netlist of this program (that of Neonscape XYZ, the same machine, was checked).
- Which way round X and Z leave the Dual configs' analog output. S7 puts it right if it is wrong.
