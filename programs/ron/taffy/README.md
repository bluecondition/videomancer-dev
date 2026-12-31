# Taffy

Drag the slider down the picture and the lines it touches stretch sideways out from the centre, then slowly snap back behind it - like pulling taffy through the image.

**P12 (Position):** Picks the scanline being pulled; lines it passes stretch and then relax behind it, so moving the slider draws a moving bulge/wake. However fast you flick it, every line on the way is touched.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Pull | 0–100% | How fast a touched line stretches out |
| K2 | Relax | 0–100% | How fast stretched lines relax back; with Spring on, how fast they wobble out |
| K3 | Height | 0–100% | Thickness of the stretch band: a single line at 0%, an eighth of the picture at 50%, the whole picture height at 100% |
| K4 | Centre | 0–511px | Width of the untouched centre strip |
| K5 | Depth | 0–100% | How much lines magnify at full stretch |
| K6 | Soft | 0–100% | Softens the band's top and bottom edges |
| S7 | Polarity | Stretch / Squeeze | Stretch outward or Squeeze inward |
| S8 | Hold | Off / On | On: freezes all current stretches in place |
| S9 | Steps | Smooth / Stepped | Smooth: gradual stretch; Stepped: four fixed levels |
| S10 | Spring | Off / On | On: lines wobble like rubber as they snap back, from stretch into squeeze and back, smaller each time |
| S11 | Mode | Sustain / One Shot | Sustain: stretch while slider stays; One Shot: stretch once |
| P12 | Position | 0–100% | Which line down the picture gets stretched |

## Presets

Init, Scanner, Long Trail, Single Line, Soft Lens, Terraces, Wake, Pinch. Init is the power-up state.

## Technical notes

- Lines stretch and relax at the same speed in every video format.
- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 4 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
