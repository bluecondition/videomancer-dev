# Grist

Film grain to mezzotint: hash-grain octaves, pores and one develop comparator re-render the video as stipple.

**P12 (Develop):** how hard the grain is developed. At 0% it is light film grain over the picture; raising the slider pushes the grain harder until, at 100%, the picture is re-drawn entirely as black-and-white stipple, a mezzotint (in colour mode, coloured stipple on black).

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Fine | 0–100% | Amount of grain, over the whole travel: from a clean print (two-tone when Develop is up) to a full spray. |
| K2 | Coarse | 0–100% | Blends the grain evenly from fine specks (0%) to big clumps like aquatint (100%). |
| K3 | Block | 8 / 16 / 32 / 64 px | Size of the grain: the coarse clumps, and in the two upper steps the fine specks as well (two and four times as big). |
| K4 | Response | 0–100% | At 0% the grain falls evenly everywhere; turning up concentrates it in the mid-tones. |
| K5 | Pits | -100–100% | Centre adds nothing. Turning left digs dark pits into the picture; turning right raises bright sparkles. |
| K6 | Exposure | 0–100% | Exposure of the print: darker to the left, lighter to the right. |
| S7 | Animate | Off / On | Off: the grain is frozen like an etching. On: it moves like living film grain, equally fast in every video format. |
| S8 | Soft | Off / On | On softens the grain into blurred clumps, with smooth blocks and blob-shaped pits. |
| S9 | Mono | Off / On | Off keeps the picture's colour; On prints in black and white. |
| S10 | Etch | Off / On | On prints with four inks (black, dark, light, white), each edge with its own stipple, so the picture keeps its mid-tones. |
| S11 | Invert | Off / On | On prints a negative image. |
| P12 | Develop | 0–100% | Light film grain at 0% up to a hard black-and-white mezzotint at 100%. |

## Presets

Init (the power-up setting), Film Stock, Mezzotint, Concrete, Corroded, Star Dust, Etched Print, Negative Plate.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 20 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
