# Pelagic

An ocean without end, seen from just above the water. Sixteen trains of waves roll toward and across the view, large ones carrying small ones; the sky, its clouds and the sun lie mirrored in them, and the light breaks into glitter where the water moves. One slider takes it from an oily calm to a storm, one knob through the whole day and night. With **Source** at Video the live picture stands on the horizon in place of the clouds and is mirrored in the sea.

After the shader "very fast procedural ocean" by afl_ext, 2017-2024 (MIT License).

**P12 (Sea):** 0% = calm, the sun a long bright patch on the water; 50% = open sea; 100% = storm, long steep waves.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Heading | 0-360 deg | Which way the waves run. A full circle: both ends are the same |
| K2 | Hour | 0-24 h | Hours after sunrise: 0 sunrise, 6 noon, 12 sunset, 18 midnight with the moon high. A full circle |
| K3 | View | 0-100% | From close above the water with half the picture sky, to high up with the horizon near the top |
| K4 | Speed | 0-100% | How fast the sea, the clouds and a passing day go: from almost still (a twelfth) to nearly four times the normal speed (50%) |
| K5 | Palette | 1-8 | Natural, Tropic, Arctic, Ember, Ultraviolet, Jade, Gold, Silver; each with its own dawn, noon, dusk and night |
| K6 | Camera | 0-100% | Video: how strongly the camera stands in the sky and in the mirror. Osc: how much of the sky is cloud |
| S7 | Day | Held / Passing | The hour stays where K2 puts it, or goes on by itself (about a minute for a day and night at normal speed) |
| S8 | Glide | Off / On | Knobs act at once, or ease to their new place |
| S9 | Sun | Small / Large | Size of the sun and the moon |
| S10 | Water | Sea / Mercury | Dark water that mirrors mostly far off, or a sea that mirrors everywhere |
| S11 | Source | Video / Osc | The camera as the sky, or built-in clouds |
| P12 | Sea | 0-100% | Calm to storm |

## Presets

Init, Golden Hour, Moonlight, Storm, Ultraviolet, Quicksilver, Passing Day, Camera Horizon.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 60 clocks (`processing_delay_clks`).
- The same picture at 1080p, 1080i and 720p. SD shows its 4:3 middle, with coarser glitter.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks. The idea of the waves, their drag, the mirror and the sky come from afl_ext's shader, used under the MIT License.
