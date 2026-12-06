# Prism Diag

A diagnostic copy of Prism v1.1.2 with a cleaner edge detector on S9, for an A/B test on the device. Switch S9 to compare:

- **S9 Clean = On (default):** Prism smooths the picture into a quiet tone first, then starts trails where that tone crosses a posterize level, at sub-pixel positions. The rainbows coming off the left and right edges of shapes should glide instead of crawling pixel by pixel, and stray trails in flat areas should mostly go.
- **S9 Clean = Off:** the v1.1.2 detector and look.

**P12 (Band W):** Width of each colour band in the trails, 1–128 px at 1080p (scaled to the same fraction of screen height at 720p and SD), with fine control at the narrow end (squared response).

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Col/Fade | 0–100 | Rainbow: rotates band colours; mono: fade to black/white |
| K2 | Edge Thr | 0–100% | Clean: how steep an edge must be to start a trail. Off: Sobel threshold as in v1.1.2 |
| K3 | Soft/Noise | 0–100% | Clean: smoothing strength in four steps (light at 0–24%, heaviest at 75–100%). Off: ignores short noisy edges (1–16 px), as in v1.1.2 |
| K4 | Poster | 0–100% | Posterize levels the trails start from (2 levels at 100%) |
| K5 | Contrast | 100–900% | Contrast boost before edge detection |
| K6 | Scheme | Rainbow / Red / Orange / Yellow / Green / Blue / Indigo / Violet | Rainbow or single-colour scheme |
| S7 | Video Key | Off / On | On: input video shows where trails end |
| S8 | Key Pos | Under / Over | Video under or over the colour bands |
| S9 | Clean | Off / On | On: new detector (smoothed tone, sub-pixel trail starts). Off: v1.1.2 detector |
| S10 | Curve En | Off / On | On: bands change width along the trail |
| S11 | Reverse | Off / On | On: rainbow order reversed |
| P12 | Band W | 0–100% | Width of each colour band; fine control for thin bands, sweeping up to huge sheets of colour |

v1.1.2's Smooth switch is gone in this copy (S9 is Clean); Off mode is v1.1.2 with Smooth off, its default.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 20 clocks (`processing_delay_clks`). The keyed source video stays 16 clocks deep, as in v1.1.2, so with S7 on it sits 4 px left of the trails.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
