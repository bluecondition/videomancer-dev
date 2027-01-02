# Vigil

One giant eye fills the screen and watches whatever moves in front of the camera. It looks there in quick small jumps, holds, and jumps again. Its pupil opens in the dark and closes in the light. The room is mirrored in the wet of the eye, and so are its own lashes and a window; along the lower lid the wet glints. When nothing moves it looks back at you, and after a few seconds it dozes off; the first movement wakes it with a start.

**P12 (Wakefulness):** 0% = shut, the lashes lying on the cheek; from about 4% a slit; 32% = drowsy; 72% = awake; 100% = startled, white all round the iris.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Pupil Size | 0-100% | 50% = the light of the scene decides; to either side the pupil is made smaller or larger |
| K2 | Iris | Own, Blue, Amber, Green, Grey, Red | The colour of the iris; Own = the scene's own colour |
| K3 | Pupil | Round, Cat, Goat, Star | The shape of the pupil |
| K4 | Nerves | 0-100% | Red veins in the white, from hair-thin to strong; restless little jumps, more blinks |
| K5 | Reflection | 0-100% | How strongly the room is mirrored in the eye |
| K6 | Camera | 0-100% | Camera strength; at 0% the eye is alone, looks about by itself, and only the window is mirrored |
| S7 | Shy | Off / On | It looks away from whatever moves, with its lids lower |
| S8 | Around It | Skin / Scene | Lids and skin, or the live camera picture around the eye |
| S9 | Gaze | Follows / Wanders | It follows movement, or looks about by itself and never dozes |
| S10 | Black Eye | Off / On | The white turns black and the iris glows into it |
| S11 | Source | Video / Osc | The camera, or two built-in moving waves |
| P12 | Wakefulness | 0-100% | From shut to startled |

## Presets

Init, Startled, Dozing, In The Scene, Night Creature, Star, Scene Colour, Avoids You.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 68 clocks (`processing_delay_clks`). The picture around the eye (S8) is live.
- The mirrored room is a picture of 128 x 60 points, newly taken in every field. Camera noise doesn't move it.
- The eye is drawn afresh for every line, at full resolution; nothing in it is a stored picture.
- With skin around it, the eye is a mirror: what moves on your left is on the left in it. With the scene around it, the eye looks at the thing itself.
- The same picture at 1080p, 1080i and 720p. SD shows its 4:3 middle: the corners of the eye lie outside.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
