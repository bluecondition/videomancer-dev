# Rotogravure

The picture runs over one to eight printing cylinders that lie across the screen. Each one shows its strip of the picture wrapped round it: stretched flat on the crown, crowded into the dark nip where two cylinders meet, narrower where the paper is further away, with a long shine on the steel.

**P12 (Curl):** from a nearly flat sheet rolling by to paper wrapped halfway round every cylinder.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Cylinders | 0-100% | One drum to eight thin rollers |
| K2 | Speed | 0-100% | How fast the paper runs |
| K3 | Perspective | 0-100% | How much further away the nips are than the crowns |
| K4 | Uneven Sizes | 0-100% | All alike to thick and thin |
| K5 | Chrome | 0-100% | The long shine and the dark in between |
| K6 | Camera | 0-100% | Strength of the camera. At 0% a printed test sheet goes through the same warp |
| S7 | Side | Outside / Hollow | The paper runs over the cylinders, or inside hollow ones |
| S8 | Direction | All Alike / Alternate | Every other cylinder turns the other way |
| S9 | Gears | One Speed / Own Speeds | Each cylinder at its own speed |
| S10 | Shift | Straight / Sideways | Neighbouring cylinders slide apart sideways |
| S11 | Source | Video / Osc | The camera, or the test sheet alone |
| P12 | Curl | 0-100% | See above |

## Presets

Init, Newspaper Run, Single Drum, Corrugated, Out of Step, Rolling Flat.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 28 clocks (`processing_delay_clks`).
- The bent picture is drawn from a small stored copy (128 x 128 points), so it is softer than the camera and one frame old at most.
- The same picture at 1080p, 1080i, 720p and SD.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
