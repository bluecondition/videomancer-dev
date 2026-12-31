# Whiplash

The picture cracked like a whip. The hand at its top jerks to one side, again and again, and the bend runs down the picture as a wave that swings and dies away. Every line keeps its full sharpness; it is only moved sideways.

**P12 (Crack):** how hard it is cracked.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Tempo | 0-100% | How often it is cracked |
| K2 | Wave Speed | 0-100% | A slow wave that winds down the picture, or a stiff one that is through in a moment |
| K3 | Ringing | 0-100% | One soft swing, or a fast one that goes on and on |
| K4 | Colour Split | 0-100% | Red and blue run down slower and faster than the rest |
| K5 | Loose End | 0-100% | Held alike everywhere, or loose at the far end |
| K6 | Camera | 0-100% | Strength of the camera. At 0% a printed test sheet goes through the same warp |
| S7 | Hand | Above / Below | Where the hand is |
| S8 | Bands | One Strip / Crosswise | Every other band of the picture swings the other way |
| S9 | Follow | Cracks Only / Movement | Whatever moves in the picture shakes the hand |
| S10 | Shiver | Off / On | Small ripples run down all the time |
| S11 | Source | Video / Osc | The camera, or the test sheet alone |
| P12 | Crack | 0-100% | See above |

## Presets

Init, Bullwhip, Torn Apart, Jelly, From Below, Loose Film.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 32 clocks (`processing_delay_clks`).
- Every line is drawn from the line before it, read at any place: at the camera's full sharpness and only a line late. The picture moves sideways only.
- The same picture at 1080p, 1080i, 720p and SD.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
