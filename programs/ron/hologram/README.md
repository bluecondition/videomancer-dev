# Hologram

The picture as a projection in the air: one colour of light, drawn in scanlines, outlines brighter than the surfaces they enclose, a soft glow, and a poor signal.

**P12 (Signal):** at 0% a clean, steady projection. Turning it up, bands of the picture slip sideways more and more often, every line starts to shake, the bar rolls faster, and near 100% the figure drops to outline only and back.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Lines | 4–24 | Scanline pitch in lines (at 1080); always a whole number of lines, two at least. |
| K2 | Outline | 0–100% | From a solid figure to outline only. |
| K3 | Light | 0–360 | The colour of the light, once round the wheel (default cyan). |
| K4 | Glow | 0–100% | How much the light spills into the air round it. |
| K5 | Bar | 0–100% | Speed of the bar that rolls down through the projection; 0 leaves it standing. |
| K6 | Video | 0–100% | Camera strength: how bright the camera makes the projection. |
| S7 | Fringe | Off / On | Red and blue edges set three pixels apart. |
| S8 | Ground | Black / Camera | Black behind the projection, or the camera picture, dim and grey. |
| S9 | Bar | Bright / Dark | The rolling bar brightens the lines it passes, or darkens them. |
| S10 | Scan | Lines / Grid | Scanlines, or scanlines cut across into a grid of dots. |
| S11 | Source | Video / Osc | Video is the live input; Osc is a built-in pattern of slow diagonal bands. |
| P12 | Signal | 0–100% | How poor the signal is: slipping bands, shaking lines, a faster bar, the figure flickering to outline. |

## Presets

Init, Clean, Amber, Wireframe, In The Room, Dot Matrix, Losing It.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Latency: 176 clocks in every mode.
- Scanlines are whole lines, so SD has fewer and coarser scanlines than HD at the same setting. The glow is a little wider at 720p than at 1080p.
