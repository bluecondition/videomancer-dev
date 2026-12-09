# Acetate (started 2026-12-06)

Coloured transparent film on a light table: Hardline's clean, symmetrical, played-by-hand geometry, now in full
colour, built from translucent layers whose overlaps make new colours (Gel: films that darken as they stack, or
Light: coloured light that adds on black). The brief is in [ACETATE.md](ACETATE.md).

Flash from `out/rev_b/ron/acetate/<name>.vmprog`; rebuild one with `./build_set.sh acetate <name>`.

## Index

| # | Program | Picture | P12 headline | Status |
|---|---|---|---|---|
| 1 | [fountain](fountain/) | Mirror-image ribbons of coloured film thrown up from the bottom on parabolic paths, crossing into the bell of a fountain | Pressure | v0.1.0 built 2026-12-06 (concept round 4), stock flow router1 seed 1 (SD Standalone on the fallback, likely 2), HD 79.9-84.8 MHz, 6,368 LC (83 %), 26 EBR (SD Dual 30); 48 mirrored ribbons on true parabolas from a per-field microcoded jet table and a per-line root solver, RGB film densities deposited into a two-bank line buffer, Gel / Light through exp tables; camera = wind; model = RTL (0 px at 720p, 1080p, NTSC, 1080i); not flashed; HD HDMI seed 1 HSYNC +0.71 ns |
| 2 | [bouquet](bouquet/) | Sixty-four mirrored double pendulums released together: chaos frays a folding fan of film into a symmetric bouquet of panes | Energy | v0.1.0 built 2026-12-07 (concept round 6), stock flow router1 seed 1, HD 79.9-84.3 MHz, 7,063 LC (92 %), 26 EBR (SD Dual 30); 64 mirrored double pendulums (32 a side, SD 24) on a pipelined vector engine, real-time physics, edges into fountain's film cell buffer; Fan / Trails, Gel / Light; camera tilts each half's gravity; model = RTL (0 px at 720p and 1080p); not flashed; HD HDMI seed 1 HSYNC +0.90 ns (data -2.37..-0.88) |
| 3 | [mandorla](mandorla/) | Rings of coloured film discs turning against each other across the whole screen, locking into the Flower of Life every few seconds and swirling apart between | Bloom | SHELVED by Ron 2026-12-08 on hardware ("just kind of a blurry mess"); v0.1.0 built 2026-12-08 (concept round 7), stock flow router1 [firmware] seed 2 (seed 1 missed HD Dual by 0.06 MHz), HD 77.5-84.7 MHz, 7,169 LC (93 %), 26 EBR (SD Dual 30); S8 Field is the default (full screen, 7 rings; Ron 12-08), Medallion the other; counter-turning polygon rings of film discs locking into the Flower of Life, a per-line disc walker into the film cell buffer; fixed disc radii, camera deepens the films (Ron's option 2 after the fit probe); SD caps rings per count; model = RTL (0 px at 720p); not flashed; HD HDMI seed 2 HSYNC -0.11 ns (seeds 3-6 no better) |
| 4 | [dichroic](dichroic/) | Rows of dichroic glass slats filling the screen, their colour set by their angle as a wave turns them, overlapping and multiplying on the light table; Twist makes rainbow helices | Twist | v0.1.0 built 2026-12-08 (concept round 7), stock flow router1 [firmware] seed 3 (HD HDMI HSYNC +0.89 ns; seed 1 also closed), HD 79.6-84.2 MHz, 7,195 LC (94 %), 24 EBR (SD Dual 28); full-screen rows of dichroic glass slats (the Fan did not fit: page fallback), colour = angle through an integer coating table, two slat tests a pixel, densities multiplied through exp tables, Rows / Columns, Transmit / Reflect, Leaded, Twist to rainbow helices; camera turns the slats; model = RTL (0 px at 720p, 1080p, NTSC, 1080i); not flashed |

Fountain was planned from its concept renders (`.ideas_work/src/frag4/fountain.html`) and built by an Opus agent
from the spec in `.acetate_work/prompts/fountain.txt`; shared overrides in `.ideas_work/build/addendum_r4.txt`.

**Concept round 7 (2026-12-08):** rows 3-4 (mandorla, dichroic) were approved by Ron from concept renders (`.ideas_work/src/frag7/`) and built by Opus 5.5 agents from `.acetate_work/prompts/<name>.txt` on the stock LZX flow, after a fit probe; shared overrides in `.ideas_work/build/addendum_r7.txt`. Dichroic's radiating Fan did not fit, so it is the page's stated fallback, full-screen Louver rows. Not flashed.
