# Graphite

The live picture as a pencil drawing on squared paper. Bent strokes in three directions land on every edge and run on past it, over pencil shading laid down in the same slanting lines. The hand never quite holds still: the drawing is made again ten times a second.

After the look of Florian Berger's (flockaroo) Shadertoy shader of 2016. The way it draws is a different one, written for this machine.

**P12 (Stroke Length):** from short, tight marks that stay on the edge (0%) to strokes that run right down the picture like long hair (100%).

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Pressure | 0-100% | From a faint pencil on the strongest edges to heavy black lines on every small one |
| K2 | Slant | 0-100% | Leans both sets of steep strokes to the left or to the right; in the middle they lean to opposite sides and cross |
| K3 | Bend | 0-100% | From ruled, straight strokes to wavy ones |
| K4 | Shading | 0-100% | From a line drawing on bare paper to dark, thickly rubbed pencil |
| K5 | Pencils | Colour, Graphite, Sepia, Blue, Sanguine, Three Pencils, Neon, Crayons | Which pencils; Three Pencils = a colour for each direction |
| K6 | Camera | 0-100% | Video: the camera over the built-in picture. Osc: the built-in picture over an empty page |
| S7 | Hand | Moving / Still | The strokes sway and are drawn again ten times a second, or stay where they are |
| S8 | Squares | On / Off | The printed squares of the paper |
| S9 | Ground | Paper / Board | Dark pencil on white paper, or light chalk on a dark board |
| S10 | Green | Drawn / Left Out | Left Out: whatever is green in the picture stays empty paper |
| S11 | Source | Video / Osc | The camera, or a built-in picture of drifting coloured shapes |
| P12 | Stroke Length | 0-100% | How far the strokes run on (see above) |

## Presets

Init, Lead Pencil, Blackboard, Three Pencils, Red Chalk, Crayons, Neon Board, Long Hair.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 76 clocks (`processing_delay_clks`). The drawing follows the live picture without a delay of its own.
- The same drawing at 1080p, 1080i, 720p and SD; coarser at 480i and 576i, where a field has few lines.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
