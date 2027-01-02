# Spot

The spot-colour trick from print and film: one colour is kept as the camera sees it and throws a glow, and everything else becomes a newspaper halftone in one ink.

**P12 (Hue):** which colour is kept, once round the wheel: red at 0, then yellow, green, cyan, blue, magenta and back to red. Each coloured thing in the room lights up in turn while the rest stays print.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Width | 0–100% | How wide a slice of the colour wheel is kept: one exact colour to nearly everything. |
| K2 | Dots | 0–100% | Halftone dot pitch, 6 to 24 pixels (at 1080). |
| K3 | Glow | 0–100% | How strongly the kept colour spills over the print round it. |
| K4 | Ink | Black, Blue, Sepia, White On Black | Ink and paper: black on newsprint, blue on white, sepia on cream, white on black. |
| K5 | Angle | 0–90 | Turns the dot screen (default 45 degrees). |
| K6 | Video | 0–100% | Camera strength: contrast and colour of the picture going into the print and the key. |
| S7 | Key | Keep / Drop | Keep the chosen colour, or keep everything except it. |
| S8 | Kept | As Seen / Flat Ink | The kept parts as the camera sees them, or as one flat ink of the chosen colour. |
| S9 | Screen | Dots / Lines | Halftone dots, or a line screen. |
| S10 | Glow | Colour / White | The glow in the kept colour, or white. |
| S11 | Source | Video / Osc | Video is the live input; Osc is a built-in pattern of slow diagonal bands. |
| P12 | Hue | 0–360 | The colour that is kept. |

## Presets

Init, Skin, Blue Things, Two Inks, All But One, Line Screen, Night Print.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Latency: 32 clocks in every mode.
- A grey or weakly coloured thing has no hue to keep: the key needs some colour in the picture. The glow is a little wider at 720p than at 1080p.
