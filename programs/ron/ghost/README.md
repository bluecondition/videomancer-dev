# Ghost

The bright part of the picture is cut out and repeated to one side again and again, each copy in the next colour of the wheel, stacked behind the one before.

**P12 (Spread):** the gap between copies. At 0% they sit on top of each other; turning it up fans them out, and at 100% six copies reach across the whole screen.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Echoes | 2–6 | How many copies trail the subject. |
| K2 | Cut | 0–100% | How bright a thing must be to be cut out and copied. |
| K3 | Hue | 0–360 | Turns the whole wheel of colours. |
| K4 | Fade | 0–100% | How much each copy dims behind the one in front. |
| K5 | Spin | -100–100% | The colours run round the wheel, one way or the other; still at the centre. |
| K6 | Video | 0–100% | Camera strength: the room behind the copies, black to full. |
| S7 | Mix | Stack / Blend | The nearest copy covers the rest, or overlapping copies mix their colours and brighten. |
| S8 | Key | Bright / Dark | Cut out the bright parts, or the dark parts. |
| S9 | Front | Camera / Colour | The subject itself as the camera sees it, or as the first colour of the wheel. |
| S10 | Fill | Shaded / Flat | Copies carry the subject's shading, or are flat cut-outs. |
| S11 | Source | Video / Osc | Video is the live input; Osc is a built-in pattern of slow diagonal bands. |
| P12 | Spread | 0–100% | The gap between copies. |

## Presets

Init, Tight Fan, Across, Blend, Cut-Outs, Shadows, Carousel.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Latency: 20 clocks in every mode.
- The copies are copies in space, not in time: they are the same moment, moved sideways. It works best with one bright subject on a darker ground; a busy, evenly lit scene gives a busy picture.
