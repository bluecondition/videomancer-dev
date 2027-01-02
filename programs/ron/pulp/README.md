# Pulp

Turns video into a 1965 newspaper/comic print: rotated CMYK halftone rosettes, dot gain, misregistration, posterized comic colour, ink linework, random comic panel layouts, speech bubbles with grawlix, and a two-colour spot-red press. The Press slider runs from clean video to newsprint to pop art.

**P12 (Press):** Clean video at the bottom, then fine newsprint. At 40% the dots have the size set by Screen; from there up to 100% they grow to four times that size, with more ink on the way, until the picture is pop art.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Screen | 8–96px | Halftone dot cell size (knob up = bigger dots) |
| K2 | Shape | Line, Diamond, Round, Ellipse, Square | Shape of the printed dots |
| K3 | Ink | 0–100% | Ink density, lighter to heavier |
| K4 | Paper | 0–100% | Paper: bright to aged yellowed pulp |
| K5 | Linework | 0–100% | Black comic outlines: none, then hairlines on the strongest edges, bold outlines at about 60%, brush strokes at the top |
| K6 | Register | 0–100% | Badly aligned press: the red and blue inks slide sideways off the black, up to 1% and 2% of the picture width, and leave coloured fringes along the edges (colour print only) |
| S7 | Color | B&W / CMYK | Black-and-white or four-colour CMYK print |
| S8 | Posterize | Off / On | On: flat comic colour at any Press |
| S9 | Panels | Off / On | On: comic panel frames |
| S10 | Bubbles | Off / On | On: speech bubbles appear |
| S11 | Spot | Off / Red | Two-colour press: black + spot red (with B&W: one red ink) |
| P12 | Press | 0–100% | Clean video, newsprint, then ever bigger pop art dots |

## Presets

- **Init**: the comic page the program starts with.
- **Daily News**: a colour newspaper photo in 13 pixel dots.
- **Sunday Funnies**: the same press with flat colours, panels and bubbles.
- **Morgue Copy**: a photo on old yellow paper, badly aligned.
- **Etching Desk**: black line screen, like an engraving.
- **Pop Art**: big dots and flat colours.
- **Misprint Comic**: a light comic page with the inks far out of line.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 16 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
