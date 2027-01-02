# Krackle

Your camera picture as a page from a cosmic comic. The light of the scene and a slow, wild noise add up to an energy, and that is printed in five flat colours, from night to glaring light. Round black dots in three sizes pile up along the borders between the colours, as in the old space comics. The picture itself is inked over it, live, with heavy blacks and thin lights, so that faces read at once. Small stars stand where it is dark.

**P12 (Energy):** 0% = night with a few islands of colour; 50% = the colours follow the scene; 100% = overload, nearly everything glows.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Fineness | 0-100% | From large dots to small ones |
| K2 | Wildness | 0-100% | From colours that follow the light of the scene to noise that tears them into islands |
| K3 | Dots | 0-100% | From a few small dots to fat ones that grow together |
| K4 | Flow | 0-100% | How fast the colours stream down across the picture, a little to the left; at 0% they stand still |
| K5 | Colours | Cosmic, Cold, Fire, Radiation, Black And White | The colours of the energy |
| K6 | Camera | 0-100% | Camera strength; at 0% two soft lights that drift past each other take the camera's place |
| S7 | Ink | On / Off | The drawing over the colours |
| S8 | Rays | Off / On | Rays that burst in from the rim, drawn anew twelve times a second |
| S9 | Print | Clean / Newsprint | A fine pattern of darker dots in the colours |
| S10 | Krackle | Black / Bright | The dots in black, or in the lightest colour, under the ink |
| S11 | Source | Video / Osc | The camera, or built-in moving lights |
| P12 | Energy | 0-100% | How much of the picture glows |

## Presets

Init, Cold, Blast, Radiation, Black and White, Overload, Newsprint, White Hot.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 28 clocks (`processing_delay_clks`). The ink is live. The colours and the dots follow within a few fields, so that camera noise doesn't move them.
- The dots stay where they are and grow and shrink with the light and the noise under them.
- After a cut to a much brighter or darker scene the colours take about a second to settle; the ink is there at once.
- The same picture at 1080p, 1080i and 720p. SD shows its 4:3 middle, and Newsprint looks like a fine weave there.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
