# Drape

Captures one scanline at the split and drapes it down the screen like fabric: a perspective fan or folding pleats, with lean, travelling sway and a fade to black. It can hang down from the split or stream up from it.

**P12 (Spread):** Fan strength: from a straight hang to the drape rushing into its vanishing point.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Split | 0–100% | Split: where the line is captured (the average of a few lines next to it, so camera grain stays calm); the picture on the other side of it stays untouched |
| K2 | Stretch | 0–100% | Stretch: how far from the split the fan begins |
| K3 | Fade | 0–100% | Fade: length of the fade to black, growing smoothly to no fade at 100% |
| K4 | Twist | 0–100% | Twist: leans the drape left or right; centre = straight |
| K5 | Onset | 0–100% | Onset: 0 = fan starts with a sharp kink; turning it up eases it in over a longer and longer bend |
| K6 | Sway | 0–100% | Sway: travelling wave that grows with depth, equally fast in every video format; bottom of travel is still |
| S7 | Blur | Off / On | On: softens the captured line (blur widens as it fans) |
| S8 | Shape | Fan / Pleat | Fan: columns converge to a vanishing point; Pleat: folds back and forth |
| S9 | Freeze | Off / On | On: holds the captured line so Split can move without recapturing |
| S10 | Hang | Down / Up | Down: the drape hangs below the split; Up: it streams from the split to the top, over the live picture below |
| S11 | Bypass | Off / On | On: passes the input through unchanged |
| P12 | Spread | 0–100% | Spread: fan strength; 100% runs the drape into its vanishing point |

## Presets

Init (the power-up setting), Long Drape, Short Tail, Top Clip, Horizon, Pleats, Wind, Tilt.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 12 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
