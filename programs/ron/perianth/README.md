# Perianth

One large flower seen from above, on a black or a white ground. Its petals stand in whorls round a heart of small florets; every petal is a curved, lit surface that throws a shadow on the one under it, away from the light. Every knob is a state of the flower: how far open, turned how far, which petal, how many petals, which colours, which kind of flower. Each can be driven by a ramp, and the petals travel from one shape to the next.

**P12 (Bloom):** 0% = a closed bud; 75% = open, filling 90% of the picture's height; 100% = the flower is larger than the screen and you look into its middle.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Rotation | 0-360° | Turns the flower once round; both ends of the knob are the same picture |
| K2 | Petal | 0-100% | Eight petal forms in a row: broad (rose), round, oval, ogive, narrow pointed, ray (daisy), straight-edged, spike |
| K3 | Petals | 0-100% | 5 petals a whorl, then 10, then 20: every petal creases down its middle and divides in two |
| K4 | Palette | 0-100% | A loop of eight colourings, blended in between: rose pink, red, orange, yellow, white, sky blue, violet, magenta |
| K5 | Fullness | 0-100% | The kind of flower: one row of petals round a large heart, through double and full, to a pompon |
| K6 | Camera | 0-100% | Source = Video: how much of the petals' colour is the camera's picture. Source = Osc: where the light stands, once round |
| S7 | Spin | Off / On | The flower turns steadily, once round in 24 seconds |
| S8 | Glide | Off / On | Knobs ease to their place, or follow at once |
| S9 | Heart | Small / Large | The heart of florets at twice the radius |
| S10 | Ground | Black / White | On white the flower throws a soft shadow on the ground |
| S11 | Source | Video / Osc | The camera's picture on the petals, or the flower's own colours |
| P12 | Bloom | 0-100% | From bud to a flower larger than the screen |

## Presets

Init, Wild Rose, Dahlia, Daisy, Star Lily, Pompon, Bud, Camera Rose.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 56 clocks (`processing_delay_clks`). There is no frame store: the flower is worked out a pixel at a time.
- The same flower at 1080p, 1080i and 720p. SD shows it round and at the same share of the height; a small heart's florets are a fine grain there.
- Spin goes by time (5/6 as fast at 50 and 25 Hz); Glide counts fields, so it takes twice as long at 30 frames a second as at 60 fields.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
