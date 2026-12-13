# Reeded

The camera behind reeded glass: every flute is a lens that squeezes, flips and repeats its slice of the picture, with a colour fringe.

**P12 (Distance):** how far behind the glass the subject is. At 0% it is against the glass and nearly clear. About 40% is the focus: every flute is one streak of colour. At 100% it is far back: every flute holds a whole mirrored view, so the picture repeats across the screen.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Flutes | 0–100% | Flute width, from 20 broad ribs across the screen to 120 fine reeds (default about 44). |
| K2 | Tilt | −45–45 | Turns the glass up to 45 degrees either way; upright at the centre. |
| K3 | Fringe | 0–100% | Colour split: red and blue bend by different amounts, so edges carry a red / blue fringe. |
| K4 | Wave | 0–100% | Hand-made glass: the flutes wander from side to side down the screen. |
| K5 | Slide | −100–100% | The glass slides sideways across the picture, either way; still at the centre. |
| K6 | Video | 0–100% | Camera strength: contrast and colour of the picture behind the glass. At 0% only the glass is left, on grey. |
| S7 | Glass | Round / Prism | Round flutes squeeze smoothly; Prism is flat-faced glass, which cuts the picture into strips that step sideways and swap places. |
| S8 | Pane | Glass / Clear Strip | Glass everywhere, or a clear strip wiped through the middle third. |
| S9 | Finish | Polished / Frosted | Frosted shakes every pixel sideways a little, like sandblasted glass. |
| S10 | Light | Ribbed / Flat | Ribbed draws each flute's own shading and highlight; Flat leaves only the bending. |
| S11 | Source | Video / Osc | Video is the live input; Osc is a built-in pattern of slow diagonal colour bands. |
| P12 | Distance | 0–100% | How far behind the glass the subject is: clear, squeezed, one streak a flute, then mirrored and repeated. |

## Presets

Init, Far Back, Slanted, Prisms, Hand Made, Bathroom Door, Clear Strip.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Latency: 272 clocks in every mode.
- The same number of flutes at SD, 720p and 1080p. Luma is carried at 8 bits behind the glass.
