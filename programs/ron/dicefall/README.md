# Dicefall

Many small numbered dice tumble down the screen, in random colours or over the live picture. The slider sets the fall speed.

**P12 (Fall):** how fast the dice fall, from a slow drift at 0 to the height of the screen in two seconds at 100 %. They never stop completely, and the speed is the same in every video format.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Count | 0–100% | How many dice are on screen. At HD up to 20, and up to 32 when they are small (28 at 50 and 60 pictures a second). At 480p and 576p up to 12 (8 with all d20s), at 480i and 576i up to 6 (4). |
| K2 | Tumble | 0–100% | How fast the dice spin as they fall; at 100 % the quickest turns once a second. At 0 they stop spinning but keep falling. |
| K3 | Light | 0–100% | Moves the light on the dice from raking in from the left to raking in from the right. |
| K4 | Size | 4–11% | Size of each die, as a share of the screen height. Turned down, more dice come in. |
| K6 | Camera | 0–100% | The live picture behind the dice. At 0 the backdrop is as S8 sets it; turned up, the picture stands behind the dice, brighter and brighter, and each die gets a thin dark outline. |
| S7 | Dice | d20 / Mix | d20 makes every die a twenty-sided die. Mix gives a random mix of d4, d6, d8, d10 and d20. |
| S8 | Backdrop | Gray / Black | What sits behind the dice while Camera is at 0: a soft gray gradient, or plain black. |
| S9 | Colour | Dice / Video | Dice gives each die a random colour. Video fills the dice with the incoming picture, shaded by their light, with black numbers. |
| P12 | Fall | 0–100% | Fall speed, from a slow drift to one screen in two seconds. |

## Presets

- **Init:** the settings it starts with.
- **Slate d20s:** the largest d20s on gray, light from the left.
- **Video Dice:** the largest dice filled with the live picture, light from above.
- **Hailstorm:** full fall, full tumble.
- **Slow Drift:** a few large dice hanging in gray, hardly moving.
- **Dice on Camera:** large dice in front of the live picture.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 16 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
