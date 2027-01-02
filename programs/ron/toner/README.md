# Toner

A photocopy of a photocopy of a photocopy. Each generation hardens the picture, eats the middle out of the solid blacks, spreads the toner and adds dirt.

**P12 (Generations):** from a first copy (soft, grey, clean) to a sixth (hard black and white, hollow blacks, fat edges, specks, streaks and drop-outs).

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Exposure | -100–100% | The copier's lighter / darker dial. |
| K2 | Hollow | 0–100% | How far large dark areas are eaten out, leaving their edges. |
| K3 | Dirt | 0–100% | Specks, drop-outs, grain and streaks from the drum. |
| K4 | Slip | 0–100% | The paper slips: the copy shears and wobbles sideways down the page. |
| K5 | Paper | White, Cream, Pink, Green, Yellow | The colour of the paper |
| K6 | Video | 0–100% | Camera strength: contrast of the picture laid on the glass. |
| S7 | Copier | Black / Colour | Black toner, or a colour copier: flat, posterised colour a little out of register. |
| S8 | Drum | Still / Roll | The streaks stand still, or roll across the page. |
| S9 | Print | Positive / Negative | Negative copies white on black. |
| S10 | Dirt | Fresh / Fixed | New dirt every field, or dirt that stays where it fell. |
| S11 | Source | Video / Osc | Video is the live input; Osc is a built-in pattern of slow diagonal bands. |
| P12 | Generations | 1–6 | How many times the copy has been copied. |

## Presets

Init, First Copy, Sixth Copy, Punk Flyer, Colour Copy, Negative, Dirty Drum.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Latency: 128 clocks in every mode.
- The area the copier compares a pixel with (for Hollow) is a little wider at 720p than at 1080p.
