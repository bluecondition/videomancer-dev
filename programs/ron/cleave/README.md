# Cleave

Splits the picture into darks and lights: darks become serrated thermal-rainbow bands, lights become TV static, with a black outline tracing the border. The slider flips which world is which, through a solarized midpoint.

**P12 (Flip):** Rotates the dark/light class wheel: mid-travel is a solarized state, full travel swaps darks and lights exactly. With a big Wave the areas change over in swells; with a small Wave they change over by brightness, and every bit of the slider's travel moves something.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Band Size | 0–100% | Size of the thermal bands in dark areas |
| K2 | Wave | 0–100% | Grows the bands from straight stripes into big chevron swells, steadily from bottom to top |
| K3 | Drift | -100–100% | Band drift direction and speed; centre stopped |
| K4 | Static Size | Fine / Medium / Coarse / Chunky | Grain size of the TV static: fine, medium, coarse or chunky |
| K5 | Boil Rate | 0–100% | With S11 on Boil: how fast the static dissolves and reforms; with S11 on Still: scrubs the grain by hand |
| K6 | Fringe | 0–100% | How much of the band colours shows in the TV static: 0% is black and white, 100% is full rainbow static |
| S7 | Patchwork | Off / On | Off: normal; On: patches of double-frequency bands |
| S8 | Contrast | Normal / Boost | Normal or boosted contrast |
| S9 | Outline | Thin / Thick | Thin or thick outline between dark and light |
| S10 | Bands | Horizontal / Vertical | Bands run horizontal or vertical |
| S11 | Grain | Still / Boil | Still: static holds (K5 scrubs it); Boil: static keeps dissolving at the K5 rate |
| P12 | Flip | 0–100% | Flips which areas get bands and which get static |

## Presets

Init (the power-up look), Thermal Scan, Solar Split, Still Negative, Vertical Rain.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 16 clocks (`processing_delay_clks`).
- Drift, wave and boil run at the same speed in every video format.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
