# Anthesis

A garden you play. It is Millefleur's endless garden (flowers between flowers between flowers, seven sizes deep, every one cut out along its own petals, the view diving in without ever arriving), but here no knob is a speed. Every knob is a state of the flowers themselves: how far they have grown, how far they have turned, what their petals are shaped like, which kinds they are, what their colours are. Turn a knob and the flowers change under your hand; let go and they stay.

The flowers are of four tribes, and each tribe has its own size. Growth brings them up one after the other, so the garden's proportions change all the way along the slider. Flower makes one tribe after the other shrink to nothing and come back as other kinds.

Nothing is stored. Every pixel works out which flowers reach it and where on their petals it lies; the petals' outlines, the kinds of flower and the colours are worked out anew from the knobs in every field.

**P12 (Growth):** 0% = buds in a dark meadow, the four tribes far apart in size; 100% = every flower as large as its place allows, one over the other.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Rotation | -100 to 100% | Turns every flower about its own middle, up to a whole turn either way (the smaller kinds two turns; half of all flowers the other way round). The odd whorls slide against the even ones and every petal leans over as it goes |
| K2 | Petal | 0-100% | The petals' outline, morphed through eight shapes: round, heart, pointed, spike, ray and thread, some of them folded in two. Inner and outer whorls and flowers of few and many petals each take their own row of shapes |
| K3 | Flower | 0-100% | The kinds of flower. Tribe after tribe shrinks to nothing and blooms again as four other kinds, each tribe four times over the knob's travel (32 kinds in all, 16 at a time) |
| K4 | Palette | 0-100% | From a garden's own colours to clashing rainbows: more colour, more contrast, and the hue runs along every petal |
| K5 | Colour | 0-100% | Turns the whole palette once round the colour wheel, the ground with it |
| K6 | Camera | 0-100% | How much the camera lights the garden. With the built-in light: how much darker the small flowers are than the large ones (depth) |
| S7 | Dive | Off / On | The view dives into the garden, a doubling in ten seconds |
| S8 | Glide | Off / On | The knobs' changes are eased, or taken at once |
| S9 | Pan | Off / On | The view wanders to the side and slowly turns |
| S10 | Invert | Off / On | Light and colours turned over |
| S11 | Source | Video / Osc | The camera, or the built-in light |
| P12 | Growth | 0-100% | The size of the flowers, tribe by tribe |

With Dive and Pan off the picture stands perfectly still until a knob is turned.

## Presets

Init, Seedlings, Full Bloom, Dahlias, Sea Urchins, Carnival, Fireworks, Porcelain.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 40 clocks (`processing_delay_clks`).
- The same picture at 1080p, 1080i and 720p. SD shows its 4:3 middle, with round flowers.
- The camera is used as light only; its colours are not.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
