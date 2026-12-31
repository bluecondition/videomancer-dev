# Cascade

Concentric circles that push each other: move the centre and rings cascade outward one-by-one, never overlapping

**P12 (Zoom/Wave):** in Rings mode it zooms the rings outward from the centre, up to 8 times wider than the Period setting; in Video mode it sets how deeply the rings ripple the picture, smoothly from none at the bottom to a strong refraction at the top.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Center X | -100–100% | Moves the centre of the rings left and right; it can go a little past the screen edge. Moving it drags the rings. |
| K2 | Center Y | -100–100% | Moves the centre of the rings up and down, dragging the rings with it. |
| K3 | Period | 0–100% | Spacing of the rings, from fine lines a few pixels apart to a few huge rings. |
| K4 | Gradient | 0–100% | Shading across each ring, in four settings across the knob: hard black and white, 4 steps, 8 steps or a smooth ramp. |
| K5 | Width | -100–100% | Balance of the black and white bands: thin white lines to the left, even bands at the centre, thin black lines to the right. In Video it makes the ripples uneven, narrow against wide. |
| K6 | Camera | 0–100% | Puts the live picture into the white rings, in its own colours; the black rings stay black. At 0 the rings are plain black and white. It does nothing with Output on Video, which already shows the picture. |
| S7 | Glide | Off / On | On: the centre glides smoothly after the knobs and Width eases into place. Off: everything follows the knobs exactly. |
| S8 | Cascade | Uniform / Cascade | Uniform moves all the rings together; Cascade makes each ring wait until the one inside reaches it and then push it outward, so the rings ripple out one by one without ever overlapping. |
| S9 | Moire | Off / On | On mixes in a half-step copy of the rings, doubling them at rest and throwing moiré arcs while they move. |
| S10 | Catch-Up | Stay / Home | Stay leaves dragged rings in their offset nest when the centre stops; Home lets them settle back to concentric. |
| S11 | Output | Rings / Video | Rings draws the circles; Video uses them as a ripple that refracts the live input instead, keeping its colours. |
| P12 | Zoom/Wave | 0–100% | In Rings, zooms the ring spacing up to 8 times; in Video, sets how deeply the rings refract the picture. |

## Presets

- **Cascade:** hard black and white rings that push each other and come home.
- **Stay Dragged:** the centre far right and up; the rings stay pushed together where it left them.
- **Fine Rings:** the same with fine rings.
- **Ripple Glass:** the live picture rippled by the rings.
- **Velvet Rings:** smooth shading, large.
- **Moire:** a pushed nest with the half-step copy on.
- **Uneven:** thin black rings.
- **Cut Glass:** the live picture through hard rings at full depth.

A nest arrives pushed only when the centre was somewhere else before.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 8 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
