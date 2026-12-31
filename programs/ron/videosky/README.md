# VideoSky

The picture engraved as a copper line-screen: parallel rules that thicken in the shadows and, with the slider, bow around the image like a banknote or 'Unknown Pleasures' relief. The Inks scheme prints it in full colour, with cyan, magenta and yellow lines at three angles.

**P12 (Relief):** Bends the lines with a softened copy of the picture, so they stay unbroken and flow around noses, cheeks and shoulders like raised engraving. Line weight follows the sharp picture. In Inks the lines bend half as far, so that the colours hold.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Ink | 0–100% | Ink amount: lighter or darker engraving |
| K2 | Contrast | 0–100% | Engraving contrast; also how far Relief bends the lines |
| K3 | Pitch | 0–100% | Line spacing, wide to very fine; zooms around the middle of the screen |
| K4 | Angle | 0–360deg | Line angle, full 360 degrees, turning around the middle of the screen |
| K5 | Waver | 0–100% | Lines wander like a shaky hand |
| K6 | Scheme | Parchment / Gallery / Night / Blueprint / Cyanotype / Copper / Inks | Colour scheme. The first six print one ink on one paper. Inks prints cyan, magenta and yellow lines at three angles on white paper, each as thick as the picture needs that ink: a woven colour pattern up close, full colour from afar |
| S7 | Cross | Off / On | On: a second set of lines crosses the first and dark areas open into a woven hatch with paper showing through. In Inks the crossing lines are a fourth ink, black, over the shadows |
| S8 | Invert | Off / On | On: inverts light and dark; in Inks the colours turn too, like a colour negative |
| S9 | Tint | Off / On | On: paper and lines take the picture's own colours; in Inks the weave stays, in shades of the picture's colour instead of the three inks |
| S10 | Width | Fixed / Modulated | Fixed: constant line weight; Modulated: weight follows brightness. In Inks, Fixed prints each ink at one weight where it is needed and leaves it out elsewhere: flat areas of eight woven colours |
| S11 | Drift | Off / On | On: the rules crawl, about one line spacing a second in every video format |
| P12 | Relief | 0–100% | Relief: brightness bends the lines like topography |

## Presets

Init (the power-up picture), Penrose Sky, Bank Note, Copper Plate, Cyanotype, Woodcut, Topography.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 12 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
