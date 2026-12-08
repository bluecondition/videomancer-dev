MANDORLA (Acetate #3)
v0.1.0 built 2026-12-08 (stock LZX flow, router1, [firmware] seed 2 on all 8 configs), not flashed.

WHAT IT DRAWS
Rings of coloured film discs round a centre disc, laid on a light table. Alternate rings turn opposite ways: at
every lock they line up into the exact Flower of Life, and between locks the petals shear into swirling rosettes.
Field (the default) carries the rings out to the corners, so the whole screen is the turning lattice; Medallion
keeps a hexagonal medallion on the light table. The films are graded from the centre to the rim (Jewel: gold,
red, violet, blue, green), and where films overlap they multiply like real gels (Gel) or add like light (Light).

CONTROLS
| Control | Name | What it does |
|---|---|---|
| K1 | Rings | 3..7 rings (stepped). Medallion: rings filling the height; Field: the disc pitch. Default 7. |
| K2 | Taper | Disc size from centre to rim at the same spacing; the large end keeps the Bloom size, the small end a quarter. |
| K3 | Count | Symmetry 3, 4, 5, 6, 7, 8, 10, 12 (ring k has count x k discs); 3, 4 and 6 lock into a whole lattice. Default 6. |
| K4 | Colour | Film sets: Jewel, Dusk, Lotus, Lagoon. |
| K5 | Turn | Bipolar speed and direction; a lock every ~4 s at the default, ~1 s at the ends; holds at each lock. |
| K6 | Camera | How far the picture deepens the films (0 % = the clean figure). Default 100 %. |
| S7 | Glide | Off / On: eases Bloom, Taper and Camera. |
| S8 | Look | Medallion / Field (default Field). |
| S9 | Blend | Gel (films multiply) / Light (films add, bright where they overlap). |
| S10 | Edge | Clean / Leaded (dark lead lines round every film edge). |
| S11 | Source | Video / Osc. |
| P12 | Bloom | Disc size against the spacing: dots, kissing coins, the Flower of Life (65 %, default), dense lace. |

CAMERA
Ron's option 2: the disc radii are fixed; the camera moves the FILM. Luma is boxed into a 64 x 32 grid (32-px
columns, a vertical one-pole); each disc reads its centre's cell once a line. Gel: where the picture is darker than
its own mean the films go deeper (density x up to 2) and slide along the ring's colour grade; Light: brighter where
the picture is bright. 25 %: a faint tone; 50 %: the subject's masses read; 100 %: the subject reads as dense
films against pale ones across the whole Field (bear: ears, head and body as deep violet / red film clusters on
pale lilac). Black input = the clean figure. Osc: a slow wave running out from the centre deepens the films instead
(rings of dense film travelling outward). Each grid row is written once a field, on the last line of its band, so
a disc reads one value for its whole height.

ENGINE
- Per field (vblank): a microcoded accumulator machine (1024 x 16 memory in 4 EBR: tables, constants,
  variables, a 482-word program assembled by mandorla.py; serial 18 x 16 multiplier). It computes the turn (eased
  half steps, hold at each lock, real time from the timing ID), the corner vectors and side steps of both turn
  senses into a 256 x 16 geometry RAM, the ring radii (Bloom, Taper), the band, the Field ring count, the film
  steps and film-depth base, and the camera mean. ~6,200 clocks at the default, 9,074 worst.
- Per line, one line ahead: the walker steps each (sense, side) group's rings with adds, culls sides against the
  line's band and the screen, and emits the discs inside the band (1 clock a disc, 3 idle after each hit). A 14-stage
  disc pipe gives each hit its edges (exact chord: a = (r + dy)(r - dy), normalised interpolated sqrt table) and its
  film (camera cell or Osc -> depth and grade shift -> palette ROM -> density x depth). Each hit is four cell
  read-modify-writes (+film at the left edge, -film at the right, split over 2-px cells by the 1/4-cell position)
  into two 1024 x 24 line banks.
- Per pixel: running sums, Gel 10^-d / Light 1 - 10^-d (exp tables), matrix, Leaded keyer, output conditioning
  ([1 2 1]/4 on Y U V, luma 13/16 above black), blanking gate. Generated parity-locked avid; one latency, 20 clocks.
- Line budget (walkclk.py): HD and 1080i carry every setting; 720p caps 12-fold at 6 rings; SD (858-clock lines)
  caps K1 per count (3-fold 4 rings, 4-fold 5, 5-fold 6, 6-fold 7, 7-fold 6, 8-fold 5, 10-fold 4, 12-fold 3) and
  compresses Bloom above its default (top ~88 %).

STATUS
- Stock LZX flow, router1, [firmware] seed = 2 (seed 1 left HD Dual at 74.19 MHz).
  HD HDMI pin skew (HSYNC vs clock): seed 2 -0.11 ns (data -3.00..-1.35). Seeds 3-6: +0.74 (but 71.3 MHz, fails),
  -0.26, -1.15, +0.03; none clearly better, so seed 2 stays. First suspect if HD HDMI shows sync lines. Rebuild:
  ./build_set.sh acetate mandorla
- Post-route Fmax / LC / EBR, seed 2:
  HD Analog 81.00 MHz, 7169 LC, 26 | SD Analog 76.82, 7335, 27 | HD HDMI 77.53, 7183, 26 | SD HDMI 85.16, 7203, 29
  HD Dual 84.73, 7305, 27 | SD Dual 85.11, 7417, 30 | HD Standalone 78.24, 7131, 26 | SD Standalone 78.76, 7283, 29
- out/rev_b/ron/acetate/mandorla.vmprog. All 8 bitstreams unpack; dupin clean; emulate_transparency 0; scan.py 0 sites.
- RTL = integer model: 720p default (black input) 0 pixels differ; Osc and a mid-turn frame match within PNG
  rounding; bear 0 streaks, ~7 % of pixels a few codes apart (the tester's luma conversion vs the model's).
- NTSC: the tester's fake 8-line vblank (6,272 clocks) is shorter than the field engine (~6,200 + the 1,024-clock
  zone), so the RTL NTSC frame is the bare light table; real NTSC vblank is ~19,000 clocks. The model's NTSC frame
  is the same Flower of Life, cropped 4:3. 1080i (dec 2): both fields draw the same lattice.

CUT / DEVIATIONS
- Option 2 (Ron): fixed radii, the camera deepens the films; the camera bilinear blend and the radius multiply are
  gone.
- Taper only shrinks (a swelling taper doubled the outer discs and overran every line budget).
- SD: fewer rings at the high counts (K1 caps above) and Bloom's top compressed; 720p: 12-fold at most 6 rings.
- Bit depth: films are 4-bit densities, so overlaps are a little darker / coarser than the float concept.
