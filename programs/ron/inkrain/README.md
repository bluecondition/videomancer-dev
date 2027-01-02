# Ink Rain

A manga page in the rain. The live picture is printed as a page of ink: solid black where it is dark, a screen of dots for the tones between, a black outline along every edge, a border round the sheet. Over the page falls rain drawn with a pen: slanted strokes in dashes, black on the light places and white on the dark ones. Every stroke falls until the scene stops it, and splashes there in a little crown of lines and drops.

**P12 (Rain):** 0% = a drizzle on a light page (short dashes, small splashes, little black); 60% = the page as approved; 100% = a cloudburst on a dark page (strokes nearly unbroken, the largest splashes, the gusts strongest).

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | How Many | 0-100% | How many strokes of rain stand across the picture, 52 to 174 |
| K2 | Slant | 0-100% | Which way the rain leans: upright at 50%, to the left below, to the right above; a slow gust sways it |
| K3 | Pen | 0-100% | From a thin pen to a brush: thicker strokes and splashes, more outline, larger dots |
| K4 | Speed | 0-100% | How fast the rain falls and the splashes open |
| K5 | Ink | Black, Blue, Sepia, Blue Rain, Red Rain | The colour of the ink, or black ink with blue or red rain |
| K6 | Camera | 0-100% | Camera strength; toward 0% the scene leaves the page (an even screen of dots is left) and the rain lands on a slow wave of its own |
| S7 | Strokes | Stop / Fall Through | The strokes end where the scene stops them, or go on below it, thinner |
| S8 | Tone | Dots / None | The screen of dots, or black and white only |
| S9 | Print | Positive / Negative | Ink and paper change places |
| S10 | Paper | White / Newsprint | White paper, or greyer paper with softer ink |
| S11 | Source | Video / Osc | The camera, or built-in moving lights |
| P12 | Rain | 0-100% | From a drizzle on a light page to a cloudburst on a dark one |

## Presets

Init, Drizzle, Cloudburst, Blueprint, Red Rain, Empty Page.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 52 clocks (`processing_delay_clks`). The page is live; where a stroke stops follows the scene a few fields behind, gliding.
- The same picture at 1080p, 1080i and 720p; at 720p the thinnest strokes and the splashes' lines are coarser. SD shows its 4:3 middle; there the dots are only four to five pixels apart and the thin ends of the strokes and the splashes' lines are one pixel wide.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
