# Afterimage

The camera as coarse one-colour dots that leave trails behind; the slider sets how long the trails last. The trails can stay, drift, zoom or spin, scatter like smoke, and be printed in 8 ink and paper colour pairs or shown over the live picture.

**P12 (Persist):** How long the trails last, spread evenly over the travel: about one frame at the bottom, twice as long every eighth of the way up, many seconds near the top. At 100% nothing ever clears (light painting; with Freeze, a picture hold).

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Feedback | Hold / Zoom In / Zoom Out / Left / Right / Up / Down / Spin | Feedback motion: hold, zoom in/out, drift L/R/U/D, or spin |
| K2 | Grid | 256x128 / 128x64 / 64x32 / 32x16 | Block grid size, from fine 256x128 to chunky 32x16 (4:3 SD uses 3/4 of the columns, 480i's finest is 180x120, so blocks keep their shape) |
| K3 | Exposure | -100–100% | Brightens or darkens the picture before it is turned into dots. Low = only the brightest parts leave dots; on the two light papers, high = only the darkest parts do |
| K4 | Dither | Bayer 8x8 / Bayer 4x4 / Threshold / Noise | Dither style: Bayer 8x8, Bayer 4x4, hard threshold, or boiling noise |
| K5 | Palette | Mono / Paper / Game Boy / Phosphor / Amber / Blueprint / Ember / Neon | Picks one of 8 ink and paper colour pairs. Paper (black ink on cream) and Game Boy (dark ink on light green) print the dark parts of the picture, the others the bright parts |
| K6 | Diffuse | 0–100% | Diffuse: how much trails randomly scatter and spread |
| S7 | Invert | Off / On | On: swaps the ink and paper colours (a negative) |
| S8 | Fade | Grain / Bayer | Trails thin out as random grain or in an even, ordered pattern |
| S9 | Mirror | Off / On | Off: normal; On: mirrors the feedback |
| S10 | Ink | Solid / Video | Solid: everything is printed in the ink colour. Video: what the camera lights now shows the live picture, and the trails are in the ink colour |
| S11 | Input | Live / Freeze | Freeze: no new dots; the ones on screen fade about 30 times slower than live trails, and still move with Feedback and Diffuse |
| P12 | Persist | 0–100% | How long the trails last, from one frame to many seconds; 100% never clears |

## Presets

| Preset | What you see |
|---|---|
| Init | The settings the program starts with |
| Camera Trails | Black and white dots with short trails |
| Tunnel | Green trails that shrink away towards the middle |
| Game Boy Smear | Large dots, dark green on light green, smearing downwards |
| Ordered Fade | The live picture in dots with pink trails that thin out in an even pattern |
| Ink Smoke | Dark shapes show the camera on cream paper and give off black smoke |
| Ember Spin | Bright parts show the camera and throw off spinning orange sparks |
| Blueprint Echo | White on blue, with a mirrored echo |

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 12 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
