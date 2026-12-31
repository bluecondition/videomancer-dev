# Fringe

Moire instrument: two line textures blended by boolean logic, scale and phase performed by hand.

**P12 (Sweep):** slides one pattern against the other, raking the moiré fringes across the screen; the fringes move far faster than the patterns themselves, so small moves make big changes.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Texture A | Circles / Squares / Spokes / Wavy H / Wavy V / Diagonal / Anti-Diag / Grid / Hex / Checker | Pattern for layer A: Circles, Squares, Spokes, Wavy H, Wavy V, Diagonal, Anti-Diag, Grid, Hex or Checker. |
| K2 | Scale A | 0–100% | Line spacing of layer A, from very wide to very fine. |
| K3 | Phase A | -100–100% | Slides layer A sideways by 16 line spacings over the full travel (Spokes make one full turn). Both ends of the knob show the same picture, so a ramp can run through them without a jump. Circles and Squares move their centre from left to right instead. |
| K4 | Texture B | Circles / Squares / Spokes / Wavy H / Wavy V / Diagonal / Anti-Diag / Grid / Hex / Checker | Pattern for layer B, from the same ten choices as Texture A. |
| K5 | Scale B | 0–100% | Line spacing of layer B. Bringing it close to Scale A blooms large interference fringes. |
| K6 | Phase B | -100–100% | The same for layer B. |
| S7 | Glide | Off / On | On: scale, phase and Sweep glide smoothly into place, taking about a second, and Phase and Sweep take the short way round. Off: they follow the knobs exactly. |
| S8 | Meet | Over / Meet | Works with Fringe to choose how the layers combine. With Fringe on Solid: Over stacks the two layers, Meet shows only where they overlap. With Fringe on: Over gives pure interference, Meet carves layer A with layer B. |
| S9 | Fringe | Solid / Fringe | Works with Meet to choose how the layers combine. Fringe gives pure interference (or a cut when Meet is on); Solid stacks or overlaps the layers. |
| S10 | Weight | Bold / Fine | Bold draws thick lines; Fine draws thin lines, leaving sparse jewels where the layers meet. |
| S11 | Ground | Black / White | Switches the ground between black and white, inverting the whole picture. |
| P12 | Sweep | -100–100% | Slides layer B up and down against layer A, raking the moiré fringes across the screen: 16 line spacings (one full turn for Spokes) from end to end, with the same picture at both ends. For Circles and Squares it moves their centre up and down. |

## Presets

- **Init**: the power-up picture, diagonal lines against spokes.
- **Twin Rings**: two sets of circles side by side, with wide bands bending round them.
- **Honeycomb**: two hexagon nets on white.
- **Zigzag Silk**: two sets of wavy lines, with tall soft zigzags between them.
- **Woven Blinds**: wavy white bands with rows of black tiles between them.
- **Tile Blooms**: two checkerboards that make rows of square flowers.
- **Ziggurat**: thin squares inside squares, crossed by diagonal lines.
- **Paper Fan**: black blocks where spokes and circles overlap, on white.

## Technical notes

- Program type: synthesis; core `yuv444_30b`.
- Input-to-output latency: 16 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
