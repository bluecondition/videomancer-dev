# Crash

An old computer that has hung. The live picture becomes a desktop of coarse dots, and over it lie windows that got stuck while they were dragged: each one leaves a trail of copies of itself behind. Some windows show the live picture, others are error boxes with a red sign and buttons, or a copying bar that never ends. The newest window lies on top with its title lit. At the end of the slider the whole thing gives up and goes to a blue screen.

**P12 (Crash):** 0% = one short trail on the desktop; more trails and longer ones as it rises; from 96% = the blue screen with its message.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Trail Length | 0-100% | How many copies a window leaves behind, from 1 to 25 |
| K2 | Window Size | 0-100% | Small windows with small letters to large ones |
| K3 | Spread | 0-100% | How far apart the copies lie, and how much a trail bends |
| K4 | Speed | 0-100% | How fast trails grow, end and start again somewhere else |
| K5 | System | 1-3 | The look of the computer: Grey, Blue or Dark |
| K6 | Camera | 0-100% | Camera strength; toward 0% the live picture in the windows and the dots of the desktop fade to plain grey |
| S7 | Desktop | Dots / Live | The desktop as coarse dots, or the plain live picture |
| S8 | Blue Screen | Off / On | The blue screen at once, whatever the slider says |
| S9 | Colour | Colour / Grey | Everything in grey |
| S10 | Picture | Normal / Negative | Light and colours turned over |
| S11 | Source | Video / Osc | The camera, or built-in moving waves |
| P12 | Crash | 0-100% | From one trail to ten, then the blue screen |

## Presets

Init, Blue, Night Shift, One Window, All At Once, The End, Long Exposure, Screen Saver.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 32 clocks (`processing_delay_clks`). The live picture in the windows and the dots of the desktop both belong to the field that is on the screen.
- The same picture at 1080p, 1080i and 720p. SD shows its 4:3 middle; letters and the thin window borders are coarser there.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
