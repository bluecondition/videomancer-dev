# Onebit

The picture on a one-bit screen. Every screen pixel is either lit or unlit, and tone comes from how the lit pixels are scattered: each pixel's rounding error is handed on to its neighbours (the dither of the first Macintosh), steadied by a fixed threshold pattern.

**P12 (Pixel):** the size of a screen pixel, in 16 steps. At 0 the screen is 640 by 360 (3-pixel squares at 1080p); at 100% it is 80 by 45 blocks, each 24 pixels across.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Contrast | 0–100% | From soft (most of the picture is scatter) to hard (mostly solid lit and unlit areas). |
| K2 | Light | -100–100% | Darker or lighter. |
| K3 | Spread | 0–100% | How much of each pixel's error is handed on. 0 is a plain threshold; 76% is the classic dither; 100% hands on all of it. |
| K4 | Steady | 0–100% | How far the threshold follows the fixed pattern. Low: free scatter, which shimmers on live video. High: the dots keep to the pattern's places. |
| K5 | Screen | Paper White, Green Phosphor, Amber, Plasma, Blue LCD, Pea Green, Ice, Neon | The colours of the screen |
| K6 | Video | 0–100% | Camera strength. At 0 the screen is an even half-lit scatter. |
| S7 | Pattern | Bayer / Hatch | The pattern Steady follows: a fine cross-hatch of dots, or diagonal lines. |
| S8 | Invert | Off / On | Lit and unlit exchanged. |
| S9 | Grid | Off / On | A dark gap between screen pixels, as on a dot-matrix panel. |
| S10 | Edges | Soft / Crisp | Crisp pushes each pixel's tone away from its neighbours above and to the left, so outlines stand out. |
| S11 | Source | Video / Osc | Video is the live input; Osc is a built-in pattern of slow diagonal bands. |
| P12 | Pixel | 1–16 | The screen pixel's size. |

Spread at 0 with Steady at 100% is a plain ordered dither.

## Presets

Init, Ordered, Amber Blocks, Pocket Camera, Plasma Panel, Hatched Ice.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Latency: 16 clocks in every mode.
- The screen has its own colours; the input's colour is not used.
- The finest screen is 640 by 360 at 1080p and 720p, 480 by 270 at 1080i and 360 by 243 at 480i (360 by 288 at 576i).
- Grid needs room in the cell: at 720p the finest setting shows only the gap between rows, and at SD the finest setting shows none.
- The field's first line is unlit.
