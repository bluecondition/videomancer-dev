# Signwriter

Your own word of up to five signs as a neon sign in a shop window, with your live picture as the street behind it. Glass tubes with a white-hot core and a coloured edge, hung in a frame on two chains, with rails, ties, black ends and a slack cable. The sign lights the scene around it, and the street goes dark and blue as it comes on. The slider is the current, from switched off to far too much.

**P12 (Current):** 0% = switched off: grey glass in front of the plain scene; up to 40% = the letters catch, one by one, with glowing embers in between; 42-60% = a steady sign; above that the tubes burn out to thick white cores, their glow spreads, one letter at a time blows and catches again, and pink light climbs up the street; 100% = everything is flooded with it and the scene starts to bleach.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | First Sign | 1-32 | The first letter: 1-26 = A to Z, 27 = !, 28 = ?, 29 = &, 30 = heart, 31 = star, 32 = blank |
| K2 | Second Sign | 1-32 | The second letter |
| K3 | Third Sign | 1-32 | The third letter |
| K4 | Fourth Sign | 1-32 | The fourth letter |
| K5 | Fifth Sign | 1-32 | The fifth letter |
| K6 | Camera | 0-100% | Camera strength; at 0% a dark wall takes the camera's place |
| S7 | Colours | One / Each Letter | A red word in a blue frame, or pink, amber, green, blue and violet letters in a warm white frame |
| S8 | Letters | Tubes / Lit Faces | Outlines in glass tube, or solid letters of glowing plastic with a dark edge |
| S9 | Chase | Off / On | The letters light up one after the other, then all together |
| S10 | Street | Dry / Wet | The whole picture through the window, or a wet street below with the sign and the scene upside down in it |
| S11 | Source | Video / Osc | The camera, or built-in moving lights |
| P12 | Current | 0-100% | From switched off to too much |

Blanks before and after the word are left out, and the word is centred: words of one to four signs get wider letters. A blank inside the word stays a gap. With five blanks only the empty frame hangs there.

## Presets

Init (VIDEO on a wet street), Open, Love (with a heart), Hot l (HOTEL, not enough current), Disco (lit faces), Too Much (ART between two stars), Bar (chase), Diner.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 56 clocks (`processing_delay_clks`). The scene behind the sign is live. The wet street shows the upper part of the same field, softly.
- The same picture at 1080p, 1080i and 720p. SD shows the 4:3 middle, so words of four and five letters are drawn narrower there and always fit.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
