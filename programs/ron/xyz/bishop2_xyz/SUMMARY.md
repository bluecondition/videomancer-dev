# Bishop II XYZ

The wireframe head of Bishop II for an X-Y monitor, drawn edge by edge by the beam. How to connect it: see
[the set's README](../README.md).

**v0.1.0 built 2026-12-23, all eight configs.** Flash `out/rev_b/ron/xyz/bishop2_xyz.vmprog`. Simulated only: not yet
seen on a monitor.

## What it draws

Bishop II's mesh (391 vertices, 809 edges) turned in true 3D. Edges that face away are dark. New: a lamp that K3
carries round the head, so the face is modelled by light instead of colour.

## Controls

| Control | Name | What it does |
|---|---|---|
| K1 | Mouth | shut .. at rest .. jaw wide open |
| K2 | Nod | chin down .. level .. chin up |
| K3 | Light | the lamp, 90 degrees to one side .. in front .. 90 degrees to the other (was Palette) |
| K4 | Expression | neutral, happy, sad, angry, surprised |
| K5 | Life | sway, blinks, glances |
| K6 | Camera | Osc: how much it talks. Video: how far the gaze and the jaw follow the picture |
| S7 | Jacks | X Y Z / Z Y X: swaps the R and B jacks |
| S8 | Facets | Off / On (default): the fine edges inside the large faces |
| S9 | Skin | Solid (default) / Glass: the far side shines through |
| S10 | Pulse | light runs along the wires |
| S11 | Source | Osc (default) / Video |
| P12 | Turn | 80 degrees to either side |

Presets: Init, Profile, Glass Skull, Nerves, Happy, Angry, Surprised, Watcher.

Bishop II's Fill and Invert are gone: there is no surface to fill.

## Engine

- **Engine:** Bishop II's 24-bit microcoded machine, once a field (430 of 512 words, 254 of 256 registers), plus the lamp.
- **Transform:** 65 clocks a stored vertex; its mirror image comes from the same products. Writes x, y and a level.
  The level is the smaller of "faces the viewer" and "faces the lamp"; the irises always shine.
- **Walker:** the edges lie in a ROM as 67 smooth trails (`gen/bxprog.py` finds them), so the beam rarely has to jump.
  An edge takes 16 .. 256 steps, a power of two, at 4 .. 8 units a step.
- **Beam:** draws along the trail until the next edge does not fit into the line. The budget changes from pass to pass,
  so joints do not stand in one place. In the Python prototype the whole head was drawn about 5 times a field at 720p,
  3 times at 1080i and not quite twice at NTSC.

`bishop2_xyz_pkg.vhd` is generated: `.heirloom_work/tools/py programs/ron/xyz/bishop2_xyz/gen/bxprog.py` (it reads the
mesh and the assembler from `programs/ron/bishop2/gen`).

## Build

| Config | Post-route Fmax | LC | RAM |
|---|---|---|---|
| HD Analog | 89.49 MHz | 5715 | 21 |
| SD Analog | 81.24 MHz | 5752 | 21 |
| HD HDMI | 81.71 MHz | 5722 | 21 |
| SD HDMI | 80.06 MHz | 5756 | 21 |
| HD Dual | 91.81 MHz | 5792 | 22 |
| SD Dual | 94.11 MHz | 5822 | 22 |
| HD Standalone | 81.35 MHz | 5817 | 21 |
| SD Standalone | 85.08 MHz | 5831 | 21 |

Stock build, default seed. HD needs 74.25 MHz, SD 27 MHz.

## Checked in simulation (netlist of the HD Analog config, beam and encoder modelled in Python)

- The default, the lamp at four places, Glass, Pulse, nod up and down, Facets off, expressions; 720p60, 1080i60, NTSC.
- Light from clock 234 to 1247 of 1280 at 720p, 264 to 1853 of 1920 at 1080i, up to 668 (NTSC) and 651 (PAL) of 720.
  No light while the beam jumps at HD. The beam is lit 35 - 50 % of the time.

## Not checked

- Any real monitor or scope.
- The HD HDMI netlist of this program (the shared timing block was checked in Hopf XYZ's).
- Which way round X and Z leave the Dual configs' analog output. S7 puts it right if it is wrong.
