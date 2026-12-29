# Bonfire

A fire in three dimensions: a thin glowing sheet in the shape of a flame, torn by rising turbulence, its folds showing through one another in yellow, orange and red. With the camera switched in, the bright parts of the live picture burn, and faces and shapes can still be read in the flames.

Made after XorDev's shader "3D Fire".

**P12 (Blaze):** without the camera, from a single candle-like flame (0%) through a torch (25%) and a bonfire (60%) to a wall of fire that fills the screen (100%). With the camera, from only the brightest points burning to everything on fire.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Size | 0-100% | How near the fire is: small and fine, or huge |
| K2 | Turbulence | 0-100% | From smooth sheets to torn, tangled threads |
| K3 | Wind | -100 to 100% | The flames lean left or right; upright in the middle, with slow gusts |
| K4 | Speed | 0-100% | From slow motion to a roaring fire; it never stops |
| K5 | Colour | 0-360° | A circle of fire colours: orange, yellow, green, cyan, blue, violet, rose and back |
| K6 | Camera | 0-100% | Video: how much the camera feeds the fire; at 0% a fire along the floor. Osc: how hot the fire burns, from embers to full |
| S7 | Burner | Floor / Both | The fire stands on the floor, or stands on the floor and hangs from the ceiling; with the camera the flames in the upper half stream downwards |
| S8 | Flame | Smooth / Shards | Flowing flames, or fire like broken glass |
| S9 | Light | Glow / Threads | Soft glow, or only the brightest threads in the dark |
| S10 | Mirror | Off / On | The left half is the right half's mirror image; with the camera only the flames' pattern is mirrored |
| S11 | Source | Video / Osc | The camera burns, or the fire alone |
| P12 | Blaze | 0-100% | How big the fire is (see above) |

## Presets

Init, Torch, Burning Scene, Wall of Fire, Gas Flame, Storm, Burning Glass, Furnace.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 40 clocks (`processing_delay_clks`). The scene is live; what burns follows the picture over a few fields.
- The same fire at 1080p, 1080i, 720p and SD. It is drawn in cells of 4 x 4 pixels, so thin threads are finest at 1080p and coarsest at 480i.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
