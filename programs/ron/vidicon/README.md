# Vidicon

The live picture through an old television camera. The tubes of such a camera hold on to light: whatever is bright leaves a charge that fades slowly. So every light that moves draws a long soft glowing tail, white at its head and coloured at its end. Round strong lights the picture goes black, the three colour tubes never quite meet, so edges carry coloured fringes, and toward the corners everything gets softer and darker.

**P12 (Lag):** how long the light hangs on. 0% = a picture with hardly any tails; 100% = tails that take many seconds to fade and reach across half the screen. The fringes and the contrast grow with it.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Tube | Three Tubes, One Tube, Colour Wheel | Three Tubes = a colour picture out of register; One Tube = black and white; Colour Wheel = one tube behind a turning colour wheel: what stands still is clean, whatever moves falls apart into red, green and blue |
| K2 | Black Halo | 0-100% | How black the picture goes round bright lights: at 0% not at all, at 100% every light sits in a deep black well |
| K3 | Registration | 0-100% | How far red and blue lie apart; with the colour wheel, how far they can come apart |
| K4 | Burn-In | 0-100% | How much light it takes to burn in: from only the brightest lamps to nearly everything |
| K5 | Slow Tube | Red, Blue, Green, Violet | Which colour fades last, so the colour of the tails. In black and white (K1 on One Tube) it is only a slight tint |
| K6 | Camera | 0-100% | Camera strength; at 0% four round lights that travel over black take the camera's place |
| S7 | Ghost | Off / On | A second, fainter picture to the right of the first |
| S8 | Low Light | Off / On | The picture itself goes dark, its tails stay |
| S9 | Picture | Normal / Negative | Light and colours turned over |
| S10 | Scan Lines | Off / On | Dark lines across the picture |
| S11 | Source | Video / Osc | The camera, or built-in moving waves |
| P12 | Lag | 0-100% | How long the light hangs on |

## Presets

Init, Apollo, Studio Ghost, Electric, Colour Wheel, Low Light, Burnt In, Negative.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 148 clocks (`processing_delay_clks`). The picture is live; its tails are one field behind it.
- The same picture at 1080p, 1080i and 720p. SD shows its 4:3 middle.
- The levels follow the scene within a second or two, so a dark scene burns in as well as a bright one.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
