# Iris

A perspective spiral dot tunnel shaped like an eye: rings of round anti-aliased dots crowd toward an off-centre pupil you steer with K1/K2. The slider splits red/green/blue copies of the dots into misregistered fringes, up to a clean RGB triad, S7 lights the dots with the incoming picture, so that the subject appears made of dots, and S8 puts the picture in place of the black or white ground.

**P12 (Split):** Fans the R/G/B dot layers apart from the pupil outward (square-law weighted). Below 3% the dots are pure white; from about 70% the rim reaches a clean RGB triad, and at 100% the outer half of the iris is triad.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Pupil X | -100–100% | Moves the pupil left/right |
| K2 | Pupil Y | -100–100% | Moves the pupil up/down |
| K3 | Pupil Size | 0–100% | Pupil size; rings go dark one at a time from the centre |
| K4 | Arms | 6–96 | Number of spiral arms of dots |
| K5 | Rings | 3–48 | Number of rings of dots |
| K6 | Twist | -100–100% | Twists the arms into spirals, either direction: straight spokes in the middle; at both ends each dot sits halfway between its neighbours in the next ring |
| S7 | Dots | Plain / Video | Plain: every dot at full strength; Video: each dot takes its brightness from the camera picture under it (in Ink the dark places print), so the subject appears made of dots, fine near the pupil and large at the rim |
| S8 | Backdrop | Solid / Video | Solid: black (Light) or white paper (Ink) ground; Video: the incoming picture replaces the ground; with S7 on Video as well it stands behind the dots at half strength |
| S9 | Mode | Light / Ink | Light: bright dots on dark; Ink: dark on light |
| S10 | Motion | Still / Flow | Still: static; Flow: dots stream outward, at the same speed in every video format |
| S11 | Iris | Framed / Full Bleed | Framed: iris circle; Full Bleed: fills screen |
| P12 | Split | 0–100% | Splits colours apart into red/green/blue copies |

## Presets

Init, Reference, Sunburst, Misregister, Vortex, Dot Portrait (the camera picture made of fine flowing dots over the whole screen), Window, Triad.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 24 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
