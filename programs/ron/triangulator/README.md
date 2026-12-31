# Triangulator

Triangle pixelation: the video is rebuilt from a lattice of flat-coloured upright and upside-down triangles, each filled with the average colour of the picture at its place. The slider sweeps from a fine triangle mosaic to a few giant shards; grid lines, a luma lift/gate, a wireframe mesh and four colour modes shape the look, and with Detail Split the triangles break into smaller ones wherever the picture has detail.

**P12 (Triangle Size):** Smooth 8-256 px triangle size (with hysteresis so pot noise can't shake the lattice): from a fine triangle mosaic that still reads as the picture to a few giant abstract shards. The triangles grow evenly outwards from the middle of the screen, so a ramp on the slider pulses in place. Larger triangles take their colour from a longer strip of the picture, so they stay calm on a grainy camera.

**S11 (Detail Split):** Faces, hands and edges are drawn in small triangles, walls and sky stay in large calm ones, and the pattern re-tiles as things move. A triangle splits at once when detail arrives and closes again a moment after it has gone, so the pattern stays steady on a grainy camera. It works at every Triangle Size; the larger the triangles, the more contrast it takes to split one. The small triangles follow every other control: Faceted folds each of them, the Luma Gate shows or hides each by its own brightness, and Grid Lines and Wireframe draw the lines inside a split triangle thinner than its outline.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Grid Colour | Black / White / Red / Orange / Yellow / Green / Blue / Violet | Grid and wireframe line colour |
| K2 | Contrast | 0–200% | Fill contrast; 50% = unchanged |
| K3 | Luma Level | 0–100% | Gate off: lifts darker triangles to this level; gate on: hides triangles below it |
| K4 | Colorize | Original / Duotone / Posterize / Hue Spin | Colour mode |
| K5 | Colorize Param | 0–100% | Per mode: saturation (50% = unchanged), duotone pair, palette shift (top = grey), or hue angle |
| K6 | Line Width | Thin / Medium / Bold / Heavy | Grid line thickness, 1-4 px |
| S7 | Grid Lines | Off / On | Triangle edges in the K1 colour |
| S8 | Luma Gate | Off / On | Show only triangles at or above the K3 level |
| S9 | Fill Mode | Faceted / Flat | Faceted: every triangle is folded down its middle, the right half a quarter darker, like cut gems; Flat: one colour per triangle |
| S10 | Wireframe | Off / On | Edges only; with the gate off they take the live video colour |
| S11 | Detail Split | Off / On | On: a triangle breaks into four small ones where the picture under it has detail; Off: all triangles have one size |
| P12 | Triangle Size | 8–256px | Triangle size, from a fine mosaic to a few giant shards |

## Presets

Init (the power-up picture), Fine Triangles, Wireframe, Duotone Pop, Posterized. All but Init use the Faceted fill.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 12 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
