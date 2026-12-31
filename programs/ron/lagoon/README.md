# Lagoon

Puts the picture underwater: ripple refraction, a rolling swell, a net of dancing light that sways with the waves, and a blue-green grade. The slider dives from dry to deep.

**P12 (Depth):** How deep the picture lies: at 0% it is untouched, and further up the ripples, waves, tint, darkness and light all grow together until the full underwater look.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Ripple | 0–95px | Fine ripple wobble of the picture |
| K2 | Waves | 0–255px | Big sideways wave sway of the picture |
| K3 | Speed | -100–100% | Wave speed and direction, the same in every video format; centre stops |
| K4 | Scale | 0–100% | Size of ripples, waves and light patterns |
| K5 | Tint | 0–100% | How strongly colours are tinted toward sea colour |
| K6 | Caustics | 0–100% | The net of light on the pool floor: from none, through thin lines, to broad bright bands |
| S7 | Hue | Aqua / Abyss | Aqua or deep abyss tint colour |
| S8 | Glitter | Off / On | On: white stars twinkle where the lines of light cross, at any Caustics setting |
| S9 | Murk | Off / On | On: picture darkens toward the bottom |
| S10 | Sea | Calm / Storm | Calm or stormy, bigger faster waves |
| S11 | Prism | Off / On | Chromatic refraction: colour splits to either side of the ripple |
| P12 | Depth | 0–100% | Untouched video to the full underwater look; everything grows together |

## Presets

Init (the power-up picture), Swimming Pool, Open Ocean, The Abyss, Storm Surge, Gentle Stream, Puddle Shimmer.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 16 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
