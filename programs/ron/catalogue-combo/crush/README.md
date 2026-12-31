# Crush

The picture as a mosaic, squeezed toward a line that swings from side to side; the slider sets how hard it is crushed.

**P12 (Collapse):** the picture squeezes toward the line, ×1 to ×64, exponential: each sixth of the travel doubles it. 100% = a ~30 px sliver on HD. With S10 on Repeat the screen fills with copies instead: 2, 4, 8, up to 64 across

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Line | 0–100% | where the picture collapses to, 0–100% of the width (in both S8 modes) |
| K2 | Sync | 0–100% | sync loss: random per-line jumps up to ±¼ of the width, the same size on screen at any Collapse |
| K3 | Roll | 0–100% | the collapse line swings slowly from side to side on its own, starting from K1; speed, the same in every video format (0 = still, 100% = about 16 seconds across the screen) |
| K4 | Cells | 2 px / 4 px / 8 px / 16 px / 32 px / 64 px / 128 px / 256 px | cell width 2, 4, 8, 16, 32, 64, 128, 256 px (deadbanded) |
| K5 | Aspect | Square / Wide / Wider / Strip | cell height = width / 1, 2, 4, 8: Square, Wide, Wider, Strip. Cells stay at least 2 lines high, so small cells grow wider instead (2 px cells become 4, 8, 16 px wide) |
| K6 | Grout | 0–100% | strength of the grid lines along the cells' edges, 1/8 of a cell thick (1–8 px / lines). The grid is never finer than about 8 px: with smaller cells each square holds several of them. 0% (the power-up setting) = no grid |
| S7 | Tiles | Square / Squeeze | Square: screen-fixed cells over the squeezed picture. Squeeze: the cells squeeze with the picture |
| S8 | Collapse | Both Sides / Right Side | Both Sides squeeze toward the line. Right Side: the left of the line stays put and the right side squeezes into it (at K1 = 0 the whole picture squeezes to the left edge) |
| S9 | Loss | Lines / Rows | Lines: every line jumps. Rows: whole cell rows jump together (bands of 8+ lines) |
| S10 | Beyond | Repeat / Stretch | what fills the screen beside the squeezed picture. Repeat: copies of the picture side by side (Right Side: only the squeezed part repeats). Stretch: the first and last cells stretched |
| S11 | Grout | Black / White | black / white grid lines |
| P12 | Collapse | 0–100% | the picture squeezes toward the line, ×1 to ×64, exponential: each sixth of the travel doubles it. 100% = a ~30 px sliver on HD, or 64 copies with S10 on Repeat |

## Presets

- **Default**: the power-up setting: the picture lightly squeezed, its lines jittering, the line swinging slowly.
- **Tile Crush**: big tiles squeezed to half width, with a grid.
- **Drain Left**: the picture squeezed against the left edge, its last colours streaming right.
- **Slow Wipe**: the squeeze opens and closes over the picture from side to side.
- **Wide Mosaic**: wide 64 px bricks with white joints.
- **Eight Copies**: eight narrow copies of the picture side by side, cut into tiles.
- **Torn Tiles**: square tiles torn sideways row by row.
- **Lost Signal**: every line thrown sideways, as with lost sync.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 28 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
