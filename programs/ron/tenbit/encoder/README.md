# Encoder

Polar data rings: every track an encoder register (Gray, barcode, vernier, Morse, radar) turning on its own.

**P12 (Density):** how many tracks fill the disc. At 0 there are four fat tracks with bold arcs; sliding up, new tracks slide in from the rim until, at 100%, 48 hairline tracks fill the screen.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Mode | Barcode / Gray / Binary / Vernier / Morse / Quadrature / Radar / Index | What the tracks encode. Barcode: stepping bars of random widths. Gray: Gray-code tracks with clock tracks. Binary: counter tracks turning at different speeds. Vernier: scales that sweep in and out of line. Morse: stepping dots and dashes. Quadrature: paired tracks that weave. Radar: sweeps with bright leading edges and fading tails. Index: wide blocks with white reference marks. |
| K2 | Pitch | 0–100% | How many segments each track has, from a few long ones to many short ones. The rings stay at full brightness all the way; segments too small to see fade to an even tone. |
| K3 | Twist | -100–100% | Shears the tracks against each other, turning spokes into spirals either way, and leans every mark. Straight at the centre. |
| K4 | Duty | 0–100% | Width of the data marks, from thin dots to nearly closed rings. In Radar it is the length of the fading tails, from short beams to a glow round the whole ring. |
| K5 | Hub | 0–100% | Size of the hub in the middle, pushing the tracks outward as it grows. The hub is a window on the input picture, drawn in the colours of the rings. |
| K6 | Camera | 0–100% | How strongly the picture shapes the disc: marks widen or narrow with brightness, and rings thin and dim in dark areas, so the subject shows as a mass through the rings. It also sets the brightness of the picture in the hub. At 0 the disc is clean and the hub is empty. |
| S7 | Shape | Circle / Polygon | Circle draws round tracks. Polygon draws octagonal ones. |
| S8 | Cut | Straight / Slant | Straight cuts the marks square. Slant shears alternate tracks opposite ways, making a herringbone. |
| S9 | Marks | Solid / Invert | Invert swaps marks and gaps. |
| S10 | Palette | Platter / Print | Platter colours each track in its own bright ink on near-black. Print shows ink on paper with a spot colour. |
| S11 | Source | Video / Osc | Video lets the input picture shape the disc; Osc uses a slowly turning built-in pattern instead, in the hub too. |
| P12 | Density | 0–100% | Number of tracks, from four fat ones to 48 hairlines. |

## Presets

Encoder, Gray Disc, Binary Clock, Vernier, Morse Slant, Weave, Radar, Lock Dial.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 68 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
