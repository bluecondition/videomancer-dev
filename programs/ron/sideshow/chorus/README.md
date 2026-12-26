# Chorus Line

A chain of paper dolls, hand in hand across the whole picture, and the scene of your camera is what they are cut from. Behind them painted paper, blue above and green below, with a soft shadow under every doll and a pale cut edge on the side the light comes from. One knob each for arms, elbows, legs, knees and the lean of the body pose the whole line at once. The slider makes them dance the can-can, each one a moment after her neighbour.

**P12 (Dance):** 0% = the pose you set, standing still; 50% = low kicks; 100% = the full can-can, legs up to the shoulders, the line hopping on the beat.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Arms | 0-100% | From hanging down, through straight out to the sides (50%), to straight up |
| K2 | Elbows | 0-100% | Bends the forearms down or up; just under 50% they are straight |
| K3 | Legs | 0-100% | Lifts one leg to the side, up to a high kick |
| K4 | Knees | 0-100% | Bends the knees; the line crouches |
| K5 | Lean | 0-100% | Leans the bodies to one side or the other; 50% is straight |
| K6 | Camera | 0-100% | Camera strength; at 0% the dolls are plain cream paper |
| S7 | Garland | Off / On | Every second doll mirrored and in the shade, like a folded paper garland |
| S8 | Dancers | Scene / Solid | Cut from the scene, or red dolls (and a blue second row) in front of the scene |
| S9 | Second Row | Off / On | A smaller row dances behind, half a beat late |
| S10 | Stage | Paper / Night | Painted paper, or a dark stage where every dancer is drawn in neon: a line of light in her own colour that glows outward into the dark and inward over the scene |
| S11 | Source | Video / Osc | The camera, or built-in moving lights |
| P12 | Dance | 0-100% | From the still pose to the full can-can |

## Presets

Init, As Posed, Garland, Solid, Two Rows, Night, Night Two Rows, Jumping Jacks.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 20 clocks (`processing_delay_clks`). The scene inside the dolls is live.
- The dance keeps its own time, 1.3 seconds a bar, at every frame rate. Knobs glide.
- The same picture at 1080p, 1080i and 720p. SD shows its 4:3 middle, three dolls instead of four; the glow of Night is narrower there and with the second row.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
