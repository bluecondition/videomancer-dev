# Cubist

A glossy Rubik's cube product shot that turns its own layers at random, with live-video stickers or backdrop, auto-spin on each axis and a turn-speed slider.

**P12 (Turn Speed):** How fast the random layer turns happen, from slow, eased quarter-turns to rapid-fire.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Yaw | 0–360deg | Turns the whole cube left/right (yaw angle) |
| K2 | Pitch | 0–360deg | Tilts the cube forward/back (pitch angle) |
| K3 | Roll | 0–360deg | Rolls the cube clockwise/anticlockwise |
| K4 | Spin Speed | 0–100% | How fast the automatic spins (S8, S9, S10) go, all three together. At the default, yaw takes 30 seconds a turn; at the bottom a minute, at the top two seconds. |
| K5 | Video | Off / White / Yellow / Red / Orange / Green / Blue / All | Video stickers: off, one sticker colour, or all stickers show the live video |
| K6 | Size | 50–170% | Cube size, 50–170% of the picture height. From about 100% on, the edges of the screen cut the cube off and its stickers become big screens. |
| S7 | Run | Solved / On | Solved: cube holds still and solved; On: layers turn at random |
| S8 | Auto Yaw | Off / On | On: cube spins continuously around yaw |
| S9 | Auto Pitch | Off / On | On: cube spins continuously around pitch |
| S10 | Auto Roll | Off / On | On: cube spins continuously around roll |
| S11 | Background | Grey / Video | Backdrop: a grey sweep, light at the top to dark at the bottom, or the live video |
| P12 | Turn Speed | 0–100% | How fast the layers turn, from slow to rapid-fire |

## Presets

Init, Hero, Glass Cube, Tumble, Red Screens, Solved, Big Screens.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 20 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
