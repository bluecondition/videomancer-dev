# Quartz

Everything bright grows a crystal down the screen, with a lit face, a shaded face and the picture at its tip.

**P12 (Length):** how far a crystal runs down the screen, from short bevels to streaks past the bottom edge.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Slope | 0–100% | How fast a crystal's sides fall away, from wide pyramids to needles. |
| K2 | Light | 0–100% | Where the lamp is: left face lit, both even at the centre, right face lit. |
| K3 | Floor | 0–100% | How bright something must be before it grows a crystal. Crystals grow from a soft copy of the picture, so each bright thing grows one large, steady crystal. |
| K4 | Hue | 0–360 | Turns the two face tints round the colour wheel; the faces always stay opposite colours. |
| K5 | Sweep | 0–100% | Swings the lamp from side to side by itself, and all crystals lean left and right with it. Still at 0%, about once a second at the top. Back at 0%, crystals hang straight and the lamp is where K2 shows. |
| K6 | Camera | 0–100% | Camera strength: fades the picture while the crystals keep growing from it. At 0% the crystals glow alone on black. With S7 on Flat it sets how tall the crystals are. |
| S7 | Tips | Picture / Flat | Picture keeps the camera at the crystal tips; Flat draws white where a crystal starts and black elsewhere, with no camera. |
| S8 | Shape | Cone / Extrude | Cone grows symmetrical crystals; Extrude pushes everything down and to the right. |
| S9 | Colour | Two-tone / White | Two-tone tints the lit and shaded faces; White draws them in grey. |
| S10 | Seeds | Bright / Dark | Chooses what grows crystals: the bright things in the picture or the dark things. |
| S11 | Source | Video / Osc | Video grows crystals from the live input; Osc uses a built-in pattern of slow coloured diagonal bands instead. |
| P12 | Length | 0–100% | How far a crystal runs down the screen, from short bevels to streaks past the bottom edge. |

## Presets

Init, Bevel, Icicles, Cut Paper, Block Letters, Lighthouse, Shadow Side, Cathedral.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 24 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
