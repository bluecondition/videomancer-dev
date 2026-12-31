# Fray

Every edge in the picture launches a filament that streams off to the right along its scanline - dashes, morse, comets, beads, sparks - so the image frays into individual pixel threads instead of an even smear.

**P12 (Length):** Filament length, from short stubs to streaks that run through every edge and across the picture.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Pattern | Dash / Morse / Comet / Beads / Sparks / Bits / Stutter / Fray | Filament pattern: dash, morse, comet, beads, sparks, bits, stutter, fray |
| K2 | Thresh | 0–100% | Edge sensitivity: how strong an edge must be to launch filaments |
| K3 | Colour | Hold / Glow / Negative / White / Rainbow / Polarity / Heat / Tint | Filament colour: edge colour, glow, negative, white, rainbow (the hues change down the picture and along each line), polarity, heat (white at the edge, then yellow, orange, red), tint |
| K4 | Period | 0–100% | Pattern repeat length along each filament, tiny to wide |
| K5 | Bundle | 0–100% | Groups neighbouring lines so filaments bundle into sheaves |
| K6 | Density | 0–100% | Fraction of edges that actually fire filaments |
| S7 | Ground | Black / Video | Off: filaments on black; On: filaments over the video |
| S8 | Motion | Frozen / Boil | Off: frozen filaments; On: filaments re-roll and boil, equally fast in every video format |
| S9 | Trigger | Both / Falling | Off: both edge directions fire; On: only bright-to-dark edges |
| S10 | Retrig | Restart / Hold | Off: filaments restart at each edge (up to the middle of Length); On: they always run through edges, longer |
| S11 | Negative | Off / On | Off: normal; On: inverts the whole picture |
| P12 | Length | 0–100% | Filament length: short dashes, then lines as long as the gap to the next edge; from the middle up more and more lines run through the edges they meet, until at 100% all of them streak across the picture |

## Presets

Init (the power-up setting), Pixel Stretch, Data Burst, Ember Trails, Etching, Rainbow Fall, Comet Silk, Bead Curtain.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 20 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
