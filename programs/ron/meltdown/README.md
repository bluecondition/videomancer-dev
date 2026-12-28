# Meltdown

Everything bright in the live picture turns to melt, white-hot, and runs down the screen. From each lamp, window or bright face hangs a comb of drips: thick and yellow at the top, thin and red at the tip. Lumps of hotter melt travel down the drips. The rest of the scene stays behind as dull, dark rock. When a bright thing moves away, what it has shed runs on down and cools out.

**P12 (Length):** 0% = short stubs under every bright thing; 60% = long drips; 100% = everything bright pours down the whole screen.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Heat | 0-100% | How bright a thing must be to melt: from only the brightest lights to nearly the whole picture |
| K2 | Flow | 0-100% | How fast the melt runs, from a slow creep to a rush |
| K3 | Cooling | 0-100% | How soon the melt loses its heat on the way: from yellow almost to the tip to red just under the top |
| K4 | Fire | 1-8 | The colours of the fire: Lava, Sulphur, Coals, Plasma, Acid, Gold, Ice, White Heat |
| K5 | Width | 0-100% | From fine threads to drips so wide that they join into a curtain |
| K6 | Camera | 0-100% | Camera strength; at 0% four round lights that drift about on black melt in the camera's place |
| S7 | Heat From | Light / Dark | The bright things melt, or the dark ones |
| S8 | Runs | Down / Up | Drips that run down, or flames that rise |
| S9 | Rock | Rough / Glass | The scene behind as grainy rock, or as smooth dark glass |
| S10 | Scene | Rock / Live | The scene behind as rock, or as the plain live picture in colour |
| S11 | Source | Video / Osc | The camera, or built-in moving waves |
| P12 | Length | 0-100% | How far the melt gets before it is cold |

## Presets

Init, Curtain, Embers, Flames, Icicles, Shadows.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 56 clocks (`processing_delay_clks`). The melt itself is live; the drips grow at the speed of Flow, so a new bright thing has its full comb after a few seconds.
- The same picture at 1080p, 1080i and 720p. SD shows its 4:3 middle.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
