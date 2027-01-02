# Harp

A curtain of glowing strings falls through the picture, each in its own colour of the rainbow, and your scene stands in it. A string stops at the first thing that differs from what it came through, from above and from below, and ends there in a bright bead, so rows of beads trace the outlines of heads and shoulders. The scene itself is dark; it is lit only where strings end on it, in their colours. Move, and the strings you break swing for a moment and settle on you again.

**P12 (Strings):** 0% = a few strings, and the scene still faintly there; 50% = the whole curtain, and the scene lit by the strings alone; above 50% two more fans of strings come in from the top corners. With Two Lamps the upper half closes the lamps' fans up and makes them brighter.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | How Many | 0-100% | From 36 wide-set strings across the screen to 120 close ones |
| K2 | Sway | 0-100% | How far the strings lean while they slowly sway; at 0% they hang straight and still |
| K3 | Haze | 0-100% | How much of the strings' light hangs in the air around them |
| K4 | Reach | 0-100% | How far a string goes: at 0% it stops at the slightest change, at 100% only at strong ones |
| K5 | Colours | Rainbow, Red, Green, Ice, White | The strings' colours; with white strings the scene keeps its own colours |
| K6 | Camera | 0-100% | Camera strength: how easily the scene stops the strings and how much of it shows; at 0% the strings hang free on black and pluck themselves |
| S7 | Strings | Stop / Pass Through | Strings end at the scene, or run on through it; the beads stay |
| S8 | From | Both Ends / Above Only | Strings from the top and the bottom, or only from the top, like icicles |
| S9 | Origin | Curtain / Two Lamps | Side by side, or fanned out from one lamp above the picture and one below it |
| S10 | Picture | Normal / Negative | Light and colours turned over |
| S11 | Source | Video / Osc | The camera, or built-in soft lights that wander |
| P12 | Strings | 0-100% | How many strings are there |

## Presets

Init, Three Ways, Icicles, Two Lamps, White Strings, Red Leaning, Pass Through, Few in Fog.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 52 clocks (`processing_delay_clks`). The scene shown in the strings' light is live. The strings feel their way through the picture of the field before, in HD all of them on every field, with 480i and 576i once in about three fields; then a bead glides to its new place in about a tenth of a second.
- The same picture at 1080p, 1080i and 720p. SD shows its 4:3 middle.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
