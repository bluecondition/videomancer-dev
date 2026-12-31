# Redshift

Treats the picture's brightness as mass: the image bends, spins and red/blue-shifts around its own bright areas, with photon rings, debris streaks, and cores collapsing into voids or white holes.

**P12 (Collapse):** Master gravity: 0 is the untouched picture, and rising adds deflection, darkens space and speeds up debris. Rings and cores form as soon as the slider leaves 0. 100% is black space with ringed singularities and spaghettified light.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Mass | 0–100% | How bright something must be to count as mass |
| K2 | Spin | -100–100% | Twists the image around masses, one way or the other (centre = none). It fades in with Collapse and is at full strength from a quarter of the slider up |
| K3 | Shells | 0–100% | Width of the glowing rings around masses; the picture shows through them |
| K4 | Doppler | 0–100% | Blue/red colour shift and fringes |
| K5 | Debris | 0–100% | How many streaks of light rain into the masses |
| K6 | Horizon | 0–100% | How easily cores form, and how far the rings close in |
| S7 | Polarity | Bright Mass / Dark Mass | Bright or dark areas act as mass |
| S8 | Core | Void / White Hole | Cores are black voids or inverted video |
| S9 | Force | Attract / Repel | Image pulled toward or pushed from masses |
| S10 | Turbulence | Off / On | On: boiling jittery warping |
| S11 | Pulse | Off / On | On: gravity slowly pulses |
| P12 | Collapse | 0–100% | Overall gravity strength: clean to full collapse |

## Presets

Init, Gravity Well, Ergosphere, White Hole, Total Collapse.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 16 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
