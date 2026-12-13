# Marey

The subject's past moments drawn all at once, each in its own colour: white where it stood still, a fan of
colours where it moved.

**P12 (Span):** how far back the oldest moment is, from now only to about 1.2 seconds.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Level | 0–100% | Where in the picture's tones the figure is cut from the ground, from the dark end to the bright end. Everything brighter than the level is the figure. |
| K2 | Hue | 0–360 deg | The colour of the present moment. The older moments follow round the colour circle from there. |
| K3 | Moments | 1–12 | How many moments are drawn. At 1 only the present figure shows, in white. |
| K4 | Twist | −100–+100% | Time runs down the screen: at the centre every row shows the same moments; turned up, the bottom of the picture is older than the top; turned down, the top is older. |
| K5 | Colours | 0–100% | How much of the colour circle the moments are spread over. At 100% the whole circle is used and a still subject adds up to white; lower settings keep the moments in neighbouring colours. |
| K6 | Video | 0–100% | Camera strength: how far the picture's own tone shades the present figure. At 0% the figure is flat colour. |
| S7 | Ground | Black / White | Black: the moments are lights on a black ground. White: the moments are colour films laid on white paper. |
| S8 | Mix | Blend / Stack | Blend adds the colours where moments overlap. Stack shows only the newest moment at each point, the older ones behind it. |
| S9 | Memory | Run / Hold | Hold stops remembering: the moments on the screen stay as they are. |
| S10 | Now | Colour / Solid | Solid draws the present figure as plain white (black on the white ground) in front of its coloured past. |
| S11 | Source | Video / Osc | Video uses the live input; Osc uses a built-in moving pattern instead. |
| P12 | Span | 0–100% | How far back the oldest moment is. At 0% all the moments sit on top of each other; at 100% the oldest is about 1.2 seconds old. |

## Presets

Init, Films On White, Stacked, Solid Now, Time Twist, Three Moments, Warm Half, Oscillator.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 20 clocks (`processing_delay_clks`).
- No frame memory: only the outline of the figure is remembered (the ends of up to three bright runs on each of
  80 to 108 rows), six pictures of it, and every moment on the screen is rebuilt from those by sliding the
  outline between two remembered pictures and between two rows.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
