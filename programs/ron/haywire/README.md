# Haywire

Analog glitch box: echo lines radiate from edges, peaks blow out into snow, P12 instability tears it apart.

**P12 (Instability):** how badly the signal breaks down. At 0 the picture is rock steady; turning it up adds line jitter, a rolling hum bar, torn bands, colour slip and snow, until at 100% the picture is torn, rolling, scattered and snowy.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Drive | 0–100% | Picture gain, from a quarter to four times brightness (the middle leaves it unchanged). Pushed up, the bright peaks blow out into snow. |
| K2 | Trigger | 0–100% | How many brightness levels launch echo lines. Low: a few contours throw long, bold trains of lines. High: many contours do, but each train is cut short by the next. Low settings hold stillest on a grainy camera. |
| K3 | Spacing | 0–100% | Distance between the echo lines, from very close to about a twelfth of the picture's width. The same setting gives the same spacing and thickness in every format. |
| K4 | Ring | 0–100% | How far each train of echoes runs before it fades, from a short burst to across the whole screen. |
| K5 | Bend | 0–100% | Lets brightness bend the echoes, so they bunch up in bright areas and snake. |
| K6 | Chaos | 0–100% | How often the lines jump and slide (between moves they hold still; at 0 they never move), and how much they wander, break up and vary in thickness. At 0 every echo is one unbroken line that copies its contour. |
| S7 | Colour | Natural / Psyche | Natural keeps the picture's own colours. Psyche maps brightness to rainbow colours that slowly drift. |
| S8 | Picture | Full / Dim | Full shows the picture at full strength. Dim lowers it so the echo lines dominate. |
| S9 | Sync | Hard / Soft | Hard restarts the echo lines at every edge, so each echo copies the edge's shape. Soft lets them run freely and edges only relight them. |
| S10 | Smear | Off / On | On makes bright areas smear and trail to the right, carrying their colour. |
| S11 | Invert | Off / On | On turns the picture into its negative before the effect; the echoes then ring from the edges of the negative. |
| P12 | Instability | 0–100% | Signal breakdown, from rock steady to torn, rolling, scattered and snowy. |

## Presets

Default, Rainbow Melt, Snake Charmer, Meltdown.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 28 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
