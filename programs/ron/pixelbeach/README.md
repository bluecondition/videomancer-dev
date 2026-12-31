# Pixel Beach

A side-on 8-bit beach driven by real shallow-water physics: swells of ever different height roll in, steepen, crash into foam and drain back, and a wash sheet comes down over the sand, leaving wet sand that dries where it touched. Sky, sun or moon, gulls, twinkling stars after sunset, and a red crab that wanders the sand and runs from the wash.

**P12 (Sun):** Rides the sun (or the moon, with S10 Night) up and down the sky; in Day the sky, the sea and the sand glide with it through gold and sunset into the dark, and the stars come out.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Rhythm | 0–100% | Tempo of the waves and surges |
| K2 | Tide | 0–100% | Water level, moves the shoreline |
| K3 | Foam | 0–100% | White water: none at 0, a full surf near 60%, foam over the whole break at 100% |
| K4 | Chop | 0–100% | Small choppy waves on top of the swell |
| K5 | Swell | 0–100% | Height of the waves, from a lazy ripple to walls of water |
| K6 | Time | 0–100% | How fast the water moves, in four steps |
| S7 | Gulls | Off / On | On: flapping gulls in the sky |
| S8 | Pixels | 16px / 8px | Big 16px or small 8px pixels |
| S9 | Storm | Off / On | On: waves half as tall again, with whitecaps |
| S10 | Sky | Day / Night | Day or night sky |
| S11 | Crab | Off / On | On: a red crab wanders the sand and runs from the wash; Off: it burrows into a fading hole |
| P12 | Sun | 0–100% | Sun or moon height; sunset colours, then stars |

## Presets

Init, Calm Morning, Golden Hour, Storm Front, Moonlit Tide, Big Pixels. Init is the power-up state.

## Technical notes

- Program type: synthesis; core `yuv444_30b`.
- `processing_delay_clks` is declared 0 (allowed for synthesis programs); the sync latency through the program is 5 clocks.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
