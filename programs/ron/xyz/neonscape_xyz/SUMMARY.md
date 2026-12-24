# Neonscape XYZ

The wireframe landscapes of [Neonscape](../../neonscape/) for an X-Y monitor, drawn stroke by stroke by the beam. How to
connect it: see [the set's README](../README.md).

**v0.1.0 built 2026-12-24, all eight configs.** Flash `out/rev_b/ron/xyz/neonscape_xyz.vmprog`. Simulated only: not yet
seen on a monitor.

## What it draws

All eight lands and all eight skies of Neonscape, with real hidden lines: the near range hides the far range or the
city, and those hide sun, moon, clouds, birds and stars. In the tunnel the floor is drawn a second time as a ceiling; on the
lake everything is drawn a second time, upside down, darker, and swaying.

## Controls

| Control | Name | What it does |
|---|---|---|
| K1 | Land | Open, Hills, Ranges, Metro, Valley, Palms (default), Strip, Tunnel |
| K2 | Sky | Sun, Sun Clouds, Sun Birds, Dusk (default), Moon, Moon Clouds, Storm, Stars |
| K3 | Fill | how many lines: outlines only .. first the sun's, then the far range's or the city's, then the near range's |
| K4 | Speed | backward .. still in the middle .. forward |
| K5 | Sheen | bands of light that travel over the lines (was Colour) |
| K6 | Camera | the picture lights the lines, and lifts ridges and roofs where it is bright |
| S7 | Jacks | X Y Z / Z Y X: swaps the R and B jacks (was Sheen on / off) |
| S8 | Skin | Solid / Glass: nothing hides anything |
| S9 | View | Drive / Pan: the land moves sideways and the car is seen from the side |
| S10 | Ground | Grid / Lake |
| S11 | Source | Video / Osc |
| P12 | Horizon | 25 .. 75 % up the picture; in the tunnel a quarter of that |

Presets: Init, Wire City, Storm Ranges, Mirror Lake, Tunnel Run, Beach Cruise, Glass Valley.

There is one beam colour, so the palettes are gone, and Fill adds lines where Neonscape rolls in gradients. From the side the
road's dashes run in front of the car, where they do not cross it.

## Engine

`xyb_land.vhd`, shared with Outrun XYZ; its header describes it. This program's part is `gen/nsprog.py`: the drawn art
(180 words), a microprogram (837 words) that works out up to 977 vertices once a field, and a table of 37 runs of vertices.

- **Hidden lines:** the ridge of the near range is drawn first, and the beam notes how high it stands in each of 128
  columns. What comes later is lit only above it. The far range or the roofs write a second such layer for the sky.
- **How often:** the default is drawn 3.2 times a field at 720p, 2.1 times at 1080i, 1.1 times at NTSC; five times is the
  limit, so that a scene of few lines is not much brighter than a full one.
- The engine needs 32,000 .. 90,000 clocks a field. An NTSC field has 225,000.

`land_pkg.vhd` is generated: `.heirloom_work/tools/py programs/ron/xyz/neonscape_xyz/gen/nsprog.py`.

## Build

| Config | Post-route Fmax | LC | RAM |
|---|---|---|---|
| HD Analog | 87.48 MHz | 6163 | 26 |
| SD Analog | 89.31 MHz | 6167 | 26 |
| HD HDMI | 87.91 MHz | 6171 | 26 |
| SD HDMI | 82.01 MHz | 6180 | 26 |
| HD Dual | 89.34 MHz | 6217 | 27 |
| SD Dual | 90.07 MHz | 6242 | 27 |
| HD Standalone | 81.03 MHz | 6240 | 26 |
| SD Standalone | 81.81 MHz | 6276 | 26 |

Stock build, `[firmware] seed = 7`. HD needs 74.25 MHz, SD 27 MHz.

**Why not the default seed:** on seeds 1, 2 and 3 router1 never finishes SD Standalone, so the stock build fails. The cause is
two sums in LZX's own sync generator with the same net on two pins; whether they stall depends on placement. On seed 7
all eight configs route at the first try, and on its two fallbacks, 8 and 9, the two Standalone configs do as well.

## Checked in simulation (netlist of the HD Analog config, beam and encoder modelled in Python)

- All presets, lands and skies, both ends of Fill, Sheen, Horizon and Speed, every switch, black, grey and camera input, the labels
  as the firmware loads them; 720p60, 720p50, 1080i60, NTSC, PAL.
- Light from clock 252 to 1241 of 1280 at 720p, 284 to 1865 of 1920 at 1080i, up to 684 (NTSC) and 682 (PAL) of 720. No
  light while the beam jumps. No flashes in 60 fields at 720p and 90 at NTSC.
- The HD HDMI netlist at 720p and 1080i: the same picture, X and Z in their places.

## Not checked

- Any real monitor or scope.
- Which way round X and Z leave the Dual configs' analog output. S7 puts it right if it is wrong.
