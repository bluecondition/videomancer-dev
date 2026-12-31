# Parallax

Luma becomes depth: bright and dark shift sideways as the camera sways; chroma reads at its own offsets, channels swap.

**P12 (Position):** camera position, bipolar (centre = flat when Sway is 0)

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Depth | 0–100% | parallax gain; floored at 1/8, so Position always moves the picture |
| K2 | Sway | 0–100% | the camera sways on its own: 0 = still and centred, then 137 s → 0.54 s per cycle in every video format (the speed doubles every 1/8 of the knob; the bottom 1/8 fades the sway in). Default 62.7% = 4.3 s |
| K3 | Focus | 0–100% | the brightness that does not move, from black to white (from white to black with S8 on Dark) |
| K4 | Swap | Off / U<>V / Y>U / U>Y / Y<>V / Rotate / Rotate Back / Complement | which channels change places; where a colour becomes the brightness (U>Y, Y<>V, Rotate, Rotate Back) it is stretched four times, for real darks and lights |
| K5 | Offset | -128–128 px | both chroma channels read ±128 px away (colour ghost); px at 1080p, scaled to the screen in other modes |
| K6 | Split | 0–127 px | U and V pulled apart in opposite directions, 0 … 127 px at 1080p (scaled to the screen in other modes) |
| S7 | Depth | Luma / Sat | depth from brightness / from colourfulness, both smoothed, so people and objects slide as whole pieces |
| S8 | Near | Bright / Dark | bright is near / dark is near, and Focus turns round: the parts that stood still now swing and the others hold |
| S9 | Chroma | Moves / Stays | moves with the luma / stays put |
| S10 | Sway | Glide / Wiggle | Glide (sine) / Wiggle (snaps between two viewpoints: a wigglegram) |
| S11 | Edges | Mirror / Wrap | what comes in from outside the picture: its mirror image / the opposite side |
| P12 | Position | -100–100% | camera position, bipolar (centre = flat when Sway is 0) |

## Presets

Default, Relief Map, Colour Ghost, Rotated.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 56 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.
- Displacements follow the screen height: the px figures are 1080p pixels (two thirds as many at 720p, half at SD), so the parallax looks the same in every mode.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
