# Updraft

Coloured smoke rises from everything bright in the live picture. The scene itself goes dim, as at night; its lights stay, and from each of them a soft column of pastel smoke climbs, leans, widens and fades. The smoke is seen through a curtain of long upright bright strands that waver, fork now and then and travel upwards with it, like silk or cigarette smoke in a beam of light. The smoke is real: it trails behind a light that moves, and after a cut the old smoke rises away while the new one grows.

**P12 (Turbulence):** 0% = smooth smoke with a few broad soft bands; 60% = the strands of the approved picture; 100% = a dense curtain of deep, close strands.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Floor | 0-100% | How bright a thing must be to give off smoke: from nearly everything to only the brightest points |
| K2 | Length | 0-100% | How far the smoke rises before it has faded: from short tufts to the whole height of the picture |
| K3 | Sway | 0-100% | How far the columns of smoke lean to and fro, and how far the strands bend |
| K4 | Colour | 1-8 | The smoke's colours: Prism, Dusk, Ember, Ice, Garden, Rose, Own (white smoke with the lights' own colour), Carnival |
| K5 | Rise | 0-100% | How fast smoke and strands climb, a quarter to four times the normal speed |
| K6 | Camera | 0-100% | Camera strength; at 0% the smoke alone on black |
| S7 | Edge | Clean / Leaded | Bright strands in dim smoke, or dark lines in bright smoke like the leading of a window |
| S8 | Way | Rising / Falling | The smoke rises, or sinks like ink in water |
| S9 | Blend | Light / Gel | Smoke as coloured light over the dim scene, or as ink on a bright print of the scene |
| S10 | Seeds | Bright / Dark | Smoke from the bright things, or from the dark ones |
| S11 | Source | Video / Osc | The camera, or built-in moving waves |
| P12 | Turbulence | 0-100% | How strongly the curtain is folded, and how deep its strands are |

## Presets

Init, Incense, Ink, Aurora, Lead Glass, Gale.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 48 clocks (`processing_delay_clks`). The scene is live; the smoke is renewed once a field and follows the picture over about a second (faster with more Rise).
- After a change of Way or Seeds the smoke takes a few seconds to follow; the strands turn round at once.
- The same picture at 1080p, 1080i and 720p. SD shows its 4:3 middle.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
