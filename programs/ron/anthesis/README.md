# Anthesis

A garden you play. It is Millefleur's endless garden (flowers between flowers between flowers, seven sizes deep, every one cut out along its own petals, the view diving in without ever arriving), but here no knob is a speed. Every knob is a state of the flowers themselves: how far they have grown, how far they have turned, how many there are, what their petals are shaped like, what their colours are. Turn a knob and the flowers change under your hand; let go and they stay.

The flowers are of four tribes, and each tribe has its own size. Growth brings them up one after the other, so the garden's proportions change all the way along the slider, and the whole garden swells with them: at the top the largest flowers are wider than the screen is tall. Density fills the garden's places; a flower that is new to the garden grows in from nothing.

Rotation and Palette are circles: the end of the knob is its beginning, so a ramp can drive either round and round without a jump.

The shapes morph; nothing fades from one picture to another. Petal moves a petal's edges and sharpens or blunts its tip. Flower splits every petal down the middle: the two halves move apart until the flower has twice the petals, and then they split again, so a flower of three petals becomes one of six and of twelve while you watch. Half the garden runs up the knob and the other half down, so there are always flowers of few petals beside flowers of many.

Nothing is stored. Every pixel works out which flowers reach it and where on their petals it lies; the petals' outlines, the kinds of flower and the colours are worked out anew from the knobs in every field.

**P12 (Growth):** 0% = buds in a dark meadow, the four tribes far apart in size; 100% = every flower as large as its place allows and the whole garden at twice the size, one flower over the other.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Rotation | 0 to 360° | Turns every flower once about its own middle (half of all flowers the other way round). The knob's end is its beginning. The odd whorls slide against the even ones and every petal leans to one side and then to the other as it goes |
| K2 | Petal | 0-100% | The petals' shape, through eight states: how sharp a petal is (blunt, round, pointed, edged, spiked) and how wide. Between two states the edges move and the tip sharpens. Inner and outer whorls take different shapes |
| K3 | Flower | 0-100% | How many petals. Every petal splits in two and the halves move apart: 3 petals become 6, then 12. Half of the flowers run up the knob, the other half down |
| K4 | Palette | 0-100% | A circle of colours: from a garden's own soft colours to clashing rainbows at half way (more colour, more contrast, the hue running along every petal) and back, while all hues turn once round the colour wheel, the ground with them. 100% is 0% again |
| K5 | Density | 0-100% | How many flowers: from an eighth of the garden's places to every one. New flowers grow in from nothing, a sixteenth of the garden at a time |
| K6 | Camera | 0-100% | How much the camera lights the garden. With the built-in light: how much darker the small flowers are than the large ones (depth) |
| S7 | Dive | Off / On | The view dives into the garden, a doubling in ten seconds |
| S8 | Glide | Off / On | The knobs' changes are eased, or taken at once |
| S9 | Pan | Off / On | The view wanders to the side and slowly turns |
| S10 | Invert | Off / On | Light and colours turned over |
| S11 | Source | Video / Osc | The camera, or the built-in light |
| P12 | Growth | 0-100% | The size of the flowers, tribe by tribe, and with them the size of the whole garden (up to twice) |

With Dive and Pan off the picture stands perfectly still until a knob is turned.

## Presets

Init, Seedlings, Full Bloom, Dahlias, Sea Urchins, Carnival, Fireworks, Porcelain.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 44 clocks (`processing_delay_clks`).
- At the HD timings colour is smoothed a little wider than light (about three pixels to each side), which keeps large jumps of colour from one pixel to the next off the HDMI output. Edges stay as sharp as light draws them.
- The same picture at 1080p, 1080i and 720p. SD shows its 4:3 middle, with round flowers.
- The camera is used as light only; its colours are not.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
