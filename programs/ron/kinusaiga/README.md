# Kinusaiga

The picture as Japanese silk patchwork (kinusaiga): it is divided into tones, and every tone is a padded piece of kimono cloth in its own print and direction, tucked into grooves cut along the outlines, all under one lamp.

**P12 (Tuck):** how far the work has come, from the bare cut board, through the cloths going in one piece after another, to deeply stuffed cushions with a strong gleam.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Pieces | 3–8 | How many tones the picture is divided into; every tone is one cloth. |
| K2 | Lamp | 0–100% | The lamp over the work: still in the middle, swings to the left of it, circles to the right, faster further out. Whole pieces brighten and darken in turn as it moves. |
| K3 | Print | 0–100% | The size of the prints, from fine to four times as large. |
| K4 | Kimono | 1–8 | The set of eight cloths: Edo, Maiko, Heian, Indigo, Maple, Noh, Spring, Sumi. |
| K5 | Smooth | 0–100% | How far the picture is simplified before it is cut, from every detail to large calm pieces. |
| K6 | Camera | 0–100% | Camera strength. At 0% it makes a picture of its own: a mountain with snow, the sun, clouds and rows of hills. |
| S7 | Flip | Off / On | Turns light and dark round: the light cloths go where the dark ones were, and Tuck starts from the other end. |
| S8 | Shuffle | Off / On | Deals the eight cloths to the tones in another order, dark next to light. |
| S9 | Cloth | Print / Damask | Printed cloth, or dyed silk whose pattern shows only in the gloss. |
| S10 | Drift | Off / On | Every cloth slides slowly along its own direction. |
| S11 | Source | Video / Osc | Works from the live input, or from a built-in pattern of lit globes. |
| P12 | Tuck | 0–100% | At 0% the cut board with the first dark piece begun. Up to 60% the cloths go in, dark to light. From there the padding grows. |

## Presets

Init, Cut Board, Half Tucked, Stuffed, Damask, Patchwork, Noh, Fuji.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 104 clocks (`processing_delay_clks`); the picture is about 24 lines late at 1080p, because it is smoothed.
- The eight prints are seigaiha (waves), asanoha (hemp leaf), shippo (linked circles), kikko (tortoiseshell), yagasuri (arrow feathers), sakura (cherry blossom), kiku (chrysanthemum) and tatewaku (rising steam).
- Prints are never drawn finer than the lines of the picture, so on 1080i and SD inputs they are coarser than at 1080p and the lower part of K3 does little (nothing at 480i).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2027 czartroniks.
