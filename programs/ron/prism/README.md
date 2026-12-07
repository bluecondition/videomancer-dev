# Prism

Rainbow edge trails: every edge in the video becomes a dispersion point spraying ROYGBIV bands to the right. It adds blowout contrast, mono colour schemes with fades, and a luma key to lay the video over or under the rainbows.

With **S9 Clean** on (the default), Prism smooths the picture into a quiet tone before it looks for edges, and starts each trail at a sub-pixel position. Rainbows glide off the edges of shapes instead of crawling pixel by pixel, and stray trails in flat areas mostly go. Switch it off for the classic, grittier Prism.

**P12 (Band W):** Width of each colour band in the trails, 1–128 px at 1080p (scaled to the same fraction of screen height at 720p and SD), with fine control at the narrow end (squared response).

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Col/Fade | 0–100 | Rainbow: rotates band colours; mono: fade to black/white |
| K2 | Edge Thr | 0–100% | How strong an edge must be to start a trail (Clean: how steep) |
| K3 | Soft/Noise | 0–100% | Clean: smoothing strength in four steps (light at 0–24%, heaviest at 75–100%). Classic: ignores short noisy edges (1–16 px) |
| K4 | Poster | 0–100% | Posterize levels the trails start from (2 levels at 100%) |
| K5 | Contrast | 100–900% | Contrast boost before edge detection |
| K6 | Scheme | Rainbow / Red / Orange / Yellow / Green / Blue / Indigo / Violet | Rainbow or single-colour scheme |
| S7 | Video Key | Off / On | On: input video shows where trails end |
| S8 | Key Pos | Under / Over | Video under or over the colour bands |
| S9 | Clean | Off / On | On: smoothed edges with sub-pixel trail starts. Off: classic Prism |
| S10 | Curve En | Off / On | On: bands change width along the trail |
| S11 | Reverse | Off / On | On: rainbow order reversed |
| P12 | Band W | 0–100% | Width of each colour band; fine control for thin bands, sweeping up to huge sheets of colour |

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 20 clocks (`processing_delay_clks`). The keyed source video is 16 clocks deep, so with S7 on it sits 4 px left of the trails.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
