# Canopy

Growth that lives in the bright and dies in the dark: lace grows down the screen in fir-tree points wherever the picture is lit, and thin threads hang into the dark and stop.

**P12 (Fertility):** how easily the growth survives, from a few threads hanging off the brightest things to dense lace and long threads reaching deep into the dark.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Cell | 2–8 | Cell size in 1080-line pixels, in steps: fine lace at 2, coarse blocks at 8. |
| K2 | Contrast | 0–100% | How sharply the picture turns growth on and off: a soft gradient of lace density at 0%, a hard switch at one tone at 100%. |
| K3 | Sprout | 0–100% | New growth born from nothing in the bright parts: none at 0% (growth only comes down from the top), a tree in every bright patch at 100%. |
| K4 | Lean | −100–100% | Upright at the centre; turn either way and the growth sweeps diagonally that way, like vines in wind. |
| K5 | Fall | −100–100% | Still at the centre; turn right and the growth streams down through the lit areas while the picture stays put, turn left and it climbs. |
| K6 | Camera | 0–100% | Camera strength: how much the picture decides where growth lives. At 0% there is no picture, only threads hanging from the top. |
| S7 | Fill | Lace / Outline | Lace draws every living cell; Outline draws only the edges of the growth, so dense lace becomes a fine wire net. |
| S8 | Lives | Bright / Dark | Bright: growth lives in the lit parts. Dark: it lives in the shadows and dies in the light. |
| S9 | Colour | White / Age | White draws cream lace; Age colours each thread by how far it has come, cream at its start, then green, then blue. |
| S10 | Roots | Top / Picture | Top hangs threads from the top edge; Picture starts with an empty top row, so everything grows from sprouts in the picture. |
| S11 | Source | Video / Osc | Video grows from the live input; Osc uses a built-in pattern of slow diagonal bands instead. |
| P12 | Fertility | 0–100% | How easily the growth survives, from a few threads off the brightest things to dense lace everywhere lit. |

## Presets

Init, Wire Net, Old Growth, Undergrowth, Vines, Rain, Big Cells.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 32 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
