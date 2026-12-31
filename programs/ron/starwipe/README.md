# Starwipe

Switcher wipes: A wipes to a generated B on the T-bar slider; anti-aliased star, iris, box and bar wipes with borders

**P12 (T-Bar):** the switcher's T-bar. At 0% you see the input video, at 100% the generated B source, and the chosen pattern wipes between them; the bottom and top 2% of travel are always clean. With Auto on, the slider sets the speed of the automatic wipe instead.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Pattern | 0–100% | Picks the wipe shape within the bank. Classic has 21: dissolve, bars, diagonal, barn doors, X doors, box, diamond, circle, eye, cross, chevrons, triangle, polygon, clock, pinwheel and fan wipes. Cheese has 4: star, sunburst, aperture and spotlight. |
| K2 | Modifier | -100–100% | Shapes the chosen pattern: tilts bars, sets the aspect of boxes, diamonds and circles, the arm width of the cross, the number of polygon sides, star points, sunburst rays or pinwheel blades, or the start angle of clock wipes. Dissolve, double fan and spotlight ignore it. |
| K3 | Origin | 0–100% | Moves the centre of iris-style wipes: screen centre at 0%, then clockwise around the corners and edge midpoints starting top-left. Wipes that enter from the screen edges ignore it. |
| K4 | Edge | -100–100% | Centre is a clean, sharp edge. Turning left softens the edge into a wide blend; turning right adds a solid border that gets thicker toward 100%. |
| K5 | Border Color | 0–100% | Colour of the border: white at the bottom, a sweep around the hue wheel, then black, then gold at the top. Only shows when Edge is turned right of centre. |
| K6 | B Source | 0–100% | The picture you wipe to: black in the bottom 5%, then plain colours once round the hue wheel over almost the whole knob, white in the top 5%. |
| S7 | Bank | Classic / Cheese | Classic: the standard switcher wipes. Cheese: star, sunburst, aperture and spotlight wipes. |
| S8 | Reverse | Off / On | On runs the wipe backwards, so B shrinks away instead of growing in. The input video still sits at the bottom of the T-bar. |
| S9 | Spin | Off / On | On rotates the pattern about one and a quarter turns as the wipe travels. |
| S10 | Tilt | Off / On | On turns the pattern by an eighth of a turn at once: bars become diagonals, the cross an X, the box stands on a corner. In the Cheese bank it is a sixteenth of a turn, so stars and sunbursts lean. Circle and spotlight look the same tilted. |
| S11 | Auto | Off / On | On runs the wipe back and forth by itself, resting briefly on the clean input and on clean B. The T-Bar then sets the speed, from about 45 seconds a cycle at 0% to about one second at 100%, the same in every video format. |
| P12 | T-Bar | 0–100% | Wipes from the input video at 0% to the B source at 100%. With Auto on, it sets the speed instead. |

## Presets

Each one stands part-way through its wipe.

- **Init**: the power-up setting, an eight-rayed star wiping to black.
- **Soft Iris**: a black circle with a wide, soft edge.
- **Barn Doors**: two green doors closing in from the sides, with a thin white border.
- **X Doors**: a black X with a thin gold border, closing over the picture.
- **Eye**: a black eye shape with a soft edge.
- **Gold Star**: a big blue star with a thin gold border.
- **Sunburst**: a spinning burst of blue rays that wipes back and forth by itself.
- **Pinwheel**: spinning purple blades that wipe back and forth by themselves.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 20 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
