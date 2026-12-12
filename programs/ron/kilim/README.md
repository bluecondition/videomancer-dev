# Kilim

Static everywhere; where the picture is bright, the same static folds into mirror symmetry and becomes ornament.

**P12 (Order):** how much of the picture's own tone range folds, from only its brightest highlights to everything but its darkest parts.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Grain | 0–100% | Size of the static, from even fine static to fine static gathered in clumps. |
| K2 | Tile | 24–96 px | Size of the folded square (in 1080-line units); the tile grid is centred on the screen. |
| K3 | Steps | 2 / 3 / 4 | 2: plain or eight-fold. 3 adds two mirrors between them. 4 adds one mirror as well. |
| K4 | Turn | 0–360 | Turns the kaleidoscope by hand: every folded tile's ornament changes as the knob turns, at any Speed. |
| K5 | Speed | −100–100% | The static drifts by itself under the folds, either way along a diagonal; still at the centre. |
| K6 | Camera | 0–100% | Camera strength. At 0% the whole screen is plain static; turning it up, the brightest parts fold first and the folded area grows. |
| S7 | Motion | Drift / Rock | Drift slides the static steadily; Rock swings it to and fro, so the kaleidoscope turns back and forth. |
| S8 | Tiles | Alike / Each its own | Alike draws every tile the same; Each its own gives every tile its own ornament. |
| S9 | Colour | Blind / Tinted | Blind is black and white; Tinted washes the camera's colour under the dots. |
| S10 | Way | Fore / Back | Fore folds the bright parts of the picture; Back folds the dark parts instead. |
| S11 | Source | Video / Osc | Video folds by the live input; Osc uses a built-in pattern of slow diagonal bands instead. |
| P12 | Order | 0–100% | How much of the picture's tone range folds (measured from its darkest to its brightest every field): only the brightest highlights at 0%, everything but the darkest parts at 100%. |

## Presets

Init, Four Steps, Patchwork, Full Carpet, Rocking, Tinted Rug, Coarse Weave.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 40 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
