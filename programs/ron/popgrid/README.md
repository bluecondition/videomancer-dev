# Popgrid

The camera as a wall of silkscreen prints: the whole picture repeated in a grid, cut to two, three or four flat tones, every tile inked in its own colours.

**P12 (Run):** at 0% the wall is still, in the inks as printed. Turning it up, the inks march from tile to tile and turn round the colour wheel as they go; at 100% every tile is changing inks continuously.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Grid | 1–4 | One print, 2 x 2, 3 x 3 or 4 x 4. |
| K2 | Tones | 2–4 | Two, three or four flat tones. |
| K3 | Cut | -100–100% | Where the tones are cut: mostly dark ink to mostly light. |
| K4 | Uneven | 0–100% | How much each print is pulled lighter or darker than its neighbours. |
| K5 | Inks | Page, Neon, Pastel, One Ink, Clash, One Hue, Hot Cold, Negative | Eight sets of eight colourways. |
| K6 | Video | 0–100% | Camera strength: how much of the picture's tone is printed. At 0 every print is one flat colour. |
| S7 | Flip | Mirrored / Same | Alternate tiles mirrored, or all the same way round. |
| S8 | Hold | Live / Frozen | Frozen stops the stored picture and keeps playing the inks. |
| S9 | Frame | Black / White | The colour of the lines between the prints. |
| S10 | Cells | Smooth / Blocks | Smooth outlines, or the stored picture's cells shown as blocks. |
| S11 | Source | Video / Osc | Video is the live input; Osc is a built-in pattern of slow diagonal bands. |
| P12 | Run | 0–100% | The inks march from tile to tile and turn round the wheel. |

## Presets

Init, Four Big, Sixteen, One Print, Print Run, Neon Wall, Block Prints, Carnival.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Latency: 24 clocks in every mode.
- Every tile is a small stored copy of the picture (128 by 120 cells), so fine detail is gone at every setting. The tone range is fitted to each field's own darkest and brightest part.
- The top tiles show the last field and the bottom tiles this one; on fast movement the middle row of a 3 x 3 or 4 x 4 wall can show a small step where the two meet.
