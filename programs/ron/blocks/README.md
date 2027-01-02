# Blocks

A mosaic with every block raised by its brightness. Each cell of the picture becomes a square column seen from the front and a little above: its top carries the cell's colour, its front is in shade, and nearer columns cover the ones behind them.

**P12 (Height):** how tall a white block stands, from a third of a cell (a low relief) through three cells at 52% to five and a half cells at 100% (towers that hide the rows behind them).

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Size | 1–8 | The block's size: 16, 20, 24, 28, 32, 40, 48 or 64 pixels at 1080p. Heights grow with the block. |
| K2 | Shade | 0–100% | How dark the fronts are, from nearly black to nearly as light as the tops. |
| K3 | Floor | 0–100% | Brightness below which blocks stay flat on the ground, so only the lighter parts of the picture stand up. |
| K4 | Wave | 0–100% | A slow travelling wave added to the heights, up to one and a half cells. |
| K5 | Paint | Natural, Vivid, Mono, Heat, Neon, Gold, Ice, Night | The paint of the blocks; the last five colour each block by its brightness |
| K6 | Video | 0–100% | Camera strength. At 0 every block is the same grey and the same height. |
| S7 | Raise | Bright / Dark | Which end of the brightness range stands tallest. |
| S8 | Hold | Live / Frozen | Frozen keeps the blocks of the last picture (Wave still moves them). |
| S9 | Edges | On / Off | A darker right edge on every block and a line along the front of each top. |
| S10 | Fronts | Plain / Windows | Windows puts rows of windows on the fronts, some of them lit. |
| S11 | Source | Video / Osc | Video is the live input; Osc is a built-in pattern of slow diagonal bands. |
| P12 | Height | 0–100% | The height of a white block. |

## Presets

Init, Low Relief, Towers, Night City, Heat Map, Swell, Big Blocks.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Latency: 12 clocks in every mode.
- The blocks are drawn from the previous field's picture.
- Block colour is kept at 6 bits of luma per block and 6 bits of U and V per two-by-two blocks.
- At 1080p the grid is 120 by 67 blocks; at 720p 116 by 65 (11-pixel blocks); at 480i 90 by 60 (8 pixels by 4 field lines).
