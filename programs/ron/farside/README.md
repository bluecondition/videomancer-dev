# Farside

The whole Moon as a turning globe: Spin brings the far side round, Phase swings the sun from new to full.

**P12 (Phase):** swings the sun around the Moon: at the bottom the sun is behind it (new moon), and sliding up grows the crescent through the quarter to a full moon at the top.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Size | 0–100% | Size of the Moon, from a small disc to one larger than the screen is tall. |
| K2 | X Position | -100–100 | Moves the Moon left and right. |
| K3 | Y Position | -100–100 | Moves the Moon up and down. |
| K4 | Relief | 0–100% | Depth of the crater shadows along the line between day and night, plus a light emboss over the whole surface. |
| K5 | Turn | 0–360 | Turns the globe to choose which face is toward you; one full turn across the knob, starting from the familiar near side. It always turns the short way round. |
| K6 | Spin | -100–100 | Spins the globe. At the centre it comes home, the short way round, to the face Turn sets and stays there; either direction runs from one turn in about nine minutes up to one turn in about two seconds. The speed is the same in every video format. |
| S7 | Sky | Black / Video | Black puts the Moon on a black sky; Video shows the live picture behind it. |
| S8 | Surface | Moon / Video | Moon shows the lunar surface; Video lights the live picture as the globe's face instead. |
| S9 | Lit Side | Right / Left | Chooses whether the sun lights the Moon from the right or the left. |
| S10 | Earthshine | Faint / Bright | Light on the dark side. Faint keeps it just visible; Bright turns it deep blue at about a third of full light and gives the sunlit side a slightly warm tone. |
| S11 | Halo | Off / On | On adds a soft glow around the Moon. |
| P12 | Phase | 0–100% | Swings the sun around the Moon, from new moon to full moon. |

## Presets

- **Init**: the power-up picture, the Moon turning slowly with a halo.
- **Slow Turn**: the same picture as Init.
- **Far Side**: the side we never see, full and still.
- **Day And Night**: half lit, with bright blue earthshine, turning faster.
- **Video Globe**: the live picture lit as the globe's face.
- **Moonrise**: a large, low, almost full Moon over the live picture.
- **Crescent**: a thin crescent with bright earthshine.
- **Close Up**: a huge globe with deep crater shadows, lit from the left.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 12 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
