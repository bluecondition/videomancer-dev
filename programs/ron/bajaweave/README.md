# Bajaweave

Two swaying line oscillators woven together: vertical stripes whose sway travels up or down the screen, layered over and under at every crossing, in a fully saturated complementary colour pair, with a drop shadow and optional outlines. The live picture can be patched in to bend the ribbons.

**P12 (Speed):** Bipolar flow speed: centre = frozen, ends = about two thirds of the screen height per second each way, eased, the same vertical speed for both waves and in every video format.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Osc1 Bars | 5–125 | Number of oscillator 1 bars across the screen |
| K2 | Osc1 Wave | 0–100% | Oscillator 1 sway wavelength (about 1 to 17 cycles per screen) |
| K3 | Color | 0–360deg | Oscillator 1 hue; oscillator 2 is always its complement |
| K4 | Osc2 Bars | 5–125 | Number of oscillator 2 bars across the screen |
| K5 | Osc2 Wave | 0–100% | Oscillator 2 sway wavelength |
| K6 | Sway | 0–100% | Sway amount, from straight lines to about 4x default |
| S7 | Layering | Woven / Stacked | Over/under at every crossing, or oscillator 1 on top |
| S8 | Edges | Off / On | Dark outlines plus a highlight on the outer bends |
| S9 | Source | Osc / Camera | Osc is the pattern alone. In Camera the brightness of the picture bends the ribbons: bright parts push them to the side and make them wider, dark parts leave thin lines. Thin bars (K1, K4 up) show more of the picture. |
| S10 | Flow | Opposite / Same | Waves flow against each other, or the same way with a slow drift |
| S11 | Shape | Sine / Triangle | Smooth sine or pointed triangle sway (glides between) |
| P12 | Speed | -100–100% | Flow speed and direction; centre frozen |

## Presets

- **Init**: the state the program starts in, a pink and mint green weave with a drop shadow.
- **Slow Drift**: slim pink and green ribbons in soft waves that hardly move.
- **Frantic Stripes**: many thin outlined zigzag stripes at high speed.
- **Ribbons**: wide outlined ribbons in blue and gold, with a shadow.
- **Basket Weave**: pointed zigzag bands in green and violet, woven like a basket.
- **Op Lines**: very fine lines that shimmer in big waves where the two sets cross.
- **Stacked Snakes**: broad pink snakes lying on top of thin green ones, both going the same way.
- **Slow Loops**: pink and cyan ribbons with long, strong bends, drifting slowly.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 24 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
