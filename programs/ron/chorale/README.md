# Chorale

Stained glass sung by waves. Up to twelve waves, in two choirs, cross on the screen, and where they add up they paint: rings within rings, cut into panes, every pane a rod of glass with a light along its middle, every line of leading as wide as the next. In the heart of every rosette the painting begins again at half the size, and again inside that, without end. The whole picture keeps an exact symmetry, 4-fold to 12-fold, and slowly breathes: rosettes open, split and melt into their neighbours, and never come back quite the same.

Nothing is stored. Every pixel works out where it lies in the painting.

**P12 (Gain):** 0% = few, broad panes; 45% = rose windows; 100% = every rosette full of fine rings.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Symmetry | 4-fold, 6-fold, 8-fold, 10-fold, 12-fold | How many ways the picture turns onto itself |
| K2 | Harmony | Octave, Diagonal, Skew, Third, Far | How the second choir of waves is tuned against the first: another tuning is another pattern |
| K3 | Blend | 0-100% | How loud the second choir sings, from plain rosettes to a dense weave |
| K4 | Painting | Rose Window, Rings, Harlequin, Beads | How the rings are painted: cut into panes and petals, striped, in a checker of diamonds, or as strings of beads |
| K5 | Palette | Cathedral, Lapis, Orchid, Opal, Ember, Ice | Three families of glass, two tones each |
| K6 | Camera | 0-100% | How much the camera shines through the glass: bright places swell the rings outward and light the panes, dark places leave thin lines |
| S7 | Leading | Off / On | Black lines between the panes |
| S8 | Mirror | Off / On | Four mirrored quarters about the middle of the screen |
| S9 | Drifting | Off / On | The two choirs drift apart, and the pattern travels |
| S10 | Glass | Lit / Glow | Glass with the light behind it, or glowing tubes on black |
| S11 | Source | Video / Osc | The camera, or built-in soft lights that wander over the glass |
| P12 | Gain | 0-100% | How many rings: the slider pours new rings out of every heart |

## Presets

Init, Ember Crystal, Lapis Beads, Ice Twelvefold, Opal Eightfold, Face in Glass, Mirror Orchid, Far Choir.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 72 clocks (`processing_delay_clks`).
- The same picture at 1080p, 1080i and 720p. SD shows its 4:3 middle, with round rosettes.
- The camera is used as light only; its colours are not.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
