# Ossuary

A garden of bones. It is Anthesis's endless garden (flowers between flowers between flowers, every one cut out along its own petals, the view diving in without ever arriving), but the petals are skulls and bones: small skulls on their necks where the round petals were, bones of three sizes where the long ones were, and in the middle of many flowers a face that looks back.

No knob is a speed. Every knob is a state: how far the flowers have grown, how far they have turned, what they are made of, how wide the jaws stand open, what their colours are. Turn a knob and the garden changes under your hand; let go and it stays.

Bones walks every ring of petals along one family of things: a skull, a stout bone, a long one, a thin one. Between two of them the edges themselves move, so a skull draws in and stretches until it is a bone. Jaw opens the mouths of the skulls and of the faces, and the bones grow a joint.

Rotation and Palette are circles: the end of the knob is its beginning, so a ramp can drive either round and round without a jump.

Nothing is stored. Every pixel works out which flowers reach it and where on their petals it lies.

**P12 (Growth):** 0% = buds in the dark, the four tribes of flowers far apart in size; 100% = every flower as large as its place allows and the whole garden at twice the size.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Rotation | 0 to 360° | Turns every flower once about its own middle (half of all flowers the other way round). The knob's end is its beginning. At 0 every face stands upright |
| K2 | Bones | 0-100% | What the petals are. 0% = skulls everywhere; a third = skulls and bones in turn; round the middle the rings change over, skull for bone; 100% = bones only. In between, one thing changes its outline into the next |
| K3 | Jaw | 0-100% | The skulls and the faces open their mouths; the bones grow a joint in the middle |
| K4 | Palette | 0-100% | A circle of colours: from old bone and dried flowers to the painted skulls of a day of the dead at half way, and back, while all hues turn once round the colour wheel. 100% is 0% again |
| K5 | Density | 0-100% | How many flowers: from an eighth of the garden's places to every one. New flowers grow in from nothing |
| K6 | Camera | 0-100% | How much the camera lights the garden. With the built-in light: how much darker the small flowers are than the large ones (depth) |
| S7 | Dive | Off / On | The view dives into the garden, a doubling in ten seconds |
| S8 | Glide | Off / On | The knobs' changes are eased, or taken at once |
| S9 | Pan | Off / On | The view wanders to the side and slowly turns |
| S10 | Invert | Off / On | Light and colours turned over |
| S11 | Source | Video / Osc | The camera, or the built-in light |
| P12 | Growth | 0-100% | The size of the flowers, tribe by tribe, and with them the size of the whole garden (up to twice) |

With Dive and Pan off the picture stands perfectly still until a knob is turned.

## Presets

Init, Catacomb, Day of the Dead, Boneyard, Howl, Femur Fireworks, X-Ray, Reliquary.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 52 clocks (`processing_delay_clks`).
- The same picture at 1080p, 1080i and 720p. SD shows its 4:3 middle, with round flowers.
- The camera is used as light only; its colours are not.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
