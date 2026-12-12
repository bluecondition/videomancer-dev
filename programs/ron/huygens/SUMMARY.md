HUYGENS (programs/ron root)
v0.1.0 built 2026-12-12, not flashed. Concept round 11 (two concepts that push what is possible with no frame
buffer), built from the round-11 page after a 1-hour size probe (.huygens_work/notes.md).

What it does
  Every edge in the picture sends out waves. The picture is cut into levels by its tone (one outline at Level, or
  three); the outline is the source, and every pixel is coloured by its distance to the nearest piece of outline,
  in bands. Each edge sits in a set of rings that hug its shape, the rings of neighbouring edges meet along
  ridges, and Flow makes them travel toward or away from the outline. The camera's tone also bends the bands
  (Video), so the subject's shading shows as displaced rings.
  No frame memory. The distance comes from two partial answers, and the smaller one is used:
    confirmed  one stored line of nearest-outline vectors (cells of 4 px x 4 lines). Outline at or above the beam
               is exact to a fraction of a cell.
    borrowed   outline below the beam has not arrived yet, so the heights at which each 8-px column crossed an
               outline in the LAST field are remembered (8 a column). Each cell row turns the nearest remembered
               height of every column into a parabola; their lower envelope along the row is the distance to
               anything below.

Controls
  K1 Level    where in the field's measured tone range the outline is cut, 6 % .. 94 % of the range (default 40 %)
  K2 Palette  Night / Spectrum / Solar / Candy / Lagoon / Frost / Op / Ember (default Night). Spectrum and Frost
              carry dark keylines at the band edges; Op is black and white
  K3 Detail   Low / Medium / High / Full (default High): one-pole smoothing along the line and down the screen
              before the cut (shift 4 / 3 / 2 / 1 at SD, one more above SD)
  K4 Grow     Even, 1 .. 7 (default Even): the rings widen with distance. Past a set distance (512 px at 1, halving
              to 8 px at 7; SD 256 px halving to 8 px, where 6 and 7 are alike) each doubling of the distance
              counts as that distance once more
  K5 Flow     the rings travel: still in a small zone round the centre, toward the outline below it, away above,
              faster to either end (default +30 %). Read as it stands, no hold
  K6 Video    camera strength: the smoothed tone bends the band coordinate, 2.5 bands over the whole tone range at
              100 % (default 100 %; at 0 % the rings follow only the outline's shape). Read as it stands, no hold
  S7  Levels  One / Three (outlines at Level and at 7/16 and 7/8 of the way from Level to the brightest tone)
  S8  Draw    Bands / Lines (each band's edge a bright line with a white core, the band's middle dark)
  S9  Shade   Flat / Round (each band shaded across its width)
  S10 Waves   Through (one sweep of colour on through the outline, inside to outside) / From Edge (the bands run
              out from the outline on both sides)
  S11 Source  Video / Osc (three slow triangle ramps: across, down and on the diagonal, drifting a step a field;
              luma only)
  P12 Rings   headline: the band width on a log scale, 90 px .. 11 px at 1080 (three octaves, scaled to the
              raster's height; default 56 %). Level and Rings hold until the knob moves 4 counts

Engine (one latency in every mode: processing_delay_clks 48; the picture is drawn 13 lines below the input)
  front end   luma (or Osc) -> one-pole smoothing along the line -> every fourth pixel smoothed against the same
              column on the line above (r_vs, one stored value a column) and joined back to a value per pixel. The
              field's darkest and brightest smoothed tones are measured and eased; the thresholds are set inside
              that range. A change of level counts only once it has held for a short run.
  records     per cell, on its centre line: its level, the crossing to its right and the crossing below it
              (r_reca / r_recb, rows even / odd, one byte a cell).
  confirmed   r_line, one word a cell: the vector to the nearest outline (x, y in sixteenths of a cell), its squared
              length, the inside flag. Pass 1 right to left, 5 clocks a cell: the word above moved down a row, the
              words above-left and above-right, the cell's own crossings (a 5 x 5 seed table), the best against the
              candidate carried from the right. Final pass left to right, 7 clocks a cell, with the candidate
              carried from the left.
  borrowed    r_ent (8 heights a column, direction bit) and r_bk (head, old count, new count, rows since the
              column's last crossing). For every column of every row the two oldest live heights are read; one
              this field has found again or one the beam has passed is retired; the nearest of the rest is the
              column's offer. A column takes its first crossing always; a further one only after the column has
              been empty for g1 rows (up to 4 held) or g2 rows (up to 8): 4 / 12 rows at 1080p, 3 / 8 at 720p,
              2 / 6 at 1080i and SD progressive, 1 / 3 at 480i / 576i. Those are the crossings the rows above
              them need; crossings packed close together stand in for each other.
  envelope    each offer is squared (one serial multiplier) into a parabola and pushed on a stack (r_stk) right to
              left; each entry carries the cell where the entry beneath it takes over (a 9-step division by the
              column gap, none for gaps of 1, 2 or 4 columns), and an entry that takes over no later than the one
              above it is dropped. Read out left to right in step with the final pass: one running value, stepped
              a cell at a time and corrected by the division's remainder at each take-over.
  combine     the smaller of the two squared distances -> a serial square root (two units on alternate cells, 13
              bits, distances past 2,047 px held there) -> Grow -> a 7-step multiply to an 11-bit phase -> r_res
              (two result rows).
  display     the phase between the four cells round each pixel (the two rows mixed by the line's place between
              them, a running sum across) + the tone bend (the smoothed tone x Video at every 16th pixel, joined
              by a running sum that holds after the line's last sample) + Flow -> the band's colour from the
              palette memory (8 looks x 2 sides x 16 bands) -> Lines / keylines / Round from a small table -> gain
              -> [1 2 1]/4 on Y, U and V -> neutral outside the generated active window (white capped at 768).
  The active window is the program's own: it starts 3 or 4 clocks after the source's, whichever keeps the usual
  hsync parity, and ends on its own pixel count. Controls are read once a field in the blanking, one small sum a
  step (41 steps). Output lines 0 .. 10 are black (the first cell row is not finished before line 11).

Block RAM (26 on the HD Analog line, every written one no_rw_check, emulate_transparency 0)
  r_line 7, r_ent 6, r_stk 3, r_res 3, r_reca + r_recb 2, r_vs 2, r_bk 1, sync ring 1, palette 1.

Build
  v0.1.0 (2026-12-12), stock LZX build (./build_programs.sh ron huygens through the build queue), router1, no
  [firmware] seed. Routed Fmax (MHz) / LC / EBR:
    HD Analog      83.81  6,744  26      SD Analog      79.24  6,918  27
    HD HDMI        79.99  6,741  26      SD HDMI        80.01  6,778  29
    HD Dual        84.05  6,812  27      SD Dual        73.16  6,947  30
    HD Standalone  81.56  6,837  26      SD Standalone  76.29  6,938  29
  Seeds: seed 1 on all eight (53 - 65 s a config, no stall and no fallback). All 8 bitstreams pass iceunpack.
  vmprog: out/rev_b/ron/huygens.vmprog.
  HD HDMI pin-skew reading at seed 1 (one route): HSYNC -2.15 ns, data -3.05 .. -1.67. No sweep (on the stock core
  the reading has not predicted lines either way).
  Placement spread: this is the third full build of the day. The first (Grow one octave wider, otherwise the same
  engine) passed all eight on seed 1 (HD 76.4 - 82.6 MHz; the same netlist on HD Analog seeds 1 - 4 routed at
  79.0 / 86.0 / 81.6 / 83.2). The second (a Grow variant with one more shift step) routed HD Analog at 73.4 MHz
  on seed 1, a miss, with the other HD configs at 75.9 - 81.5; it was not kept. So a small change can move a
  config by several MHz either way: read every config's Fmax after any rebuild, and use [firmware] seed if one
  lands under 74.25.
  Fit history: the size probe (engine core, standalone yosys) gave 3,467 LC after its one restructure. The first
  whole program routed at 70.9 MHz and 7,017 LC on HD Analog. One change set brought it to about 6,740 LC and
  the timing above: the envelope's take-over decided in one clock and done in the next, subtract operands held
  inverted, the smoothing shifters shared, one oscillator drift counter, no hold on Flow and Video, the output
  filter's registers used as the outputs, a counter in place of the display's clamp logic, the record memory's
  word held in fabric before use, the remembered-crossing step's sums made ahead, and the root's choice between the
  two fields decided a clock early.

Verification
  RTL against the whole-number model (.huygens_work/model.py; the row controller, list scanner, squarer, envelope
  builder and read-out are modelled clock by clock). Every logged event of the engine identical and 0 differing
  pixels in Y, U and V, test frame at the defaults unless named, decimation 1:
    720p; 720p selfie with Three levels, Full detail, Lines, Round, Spectrum; 720p bear with From Edge, Grow 4,
    Flow +56 %, Rings 100 %, Solar; 720p Osc with Video 39 %, Level 68 %, Op, Rings 20 %; NTSC 480i (both fields);
    1080p; 1080i (both fields). After the last change (Grow's scale, nothing else): 720p Grow 7; NTSC selfie
    with Lines at Grow 6 and at Grow 7 (the two pictures identical, as meant).
  Accuracy of the model's distances against an exact distance field, with the hardware's line lengths (error at
  every cell centre, pixels):
    1080p defaults          mean 0.57, 99 % under 4.0, cells more than 16 px out: 22 of 129,600
    1080p selfie Three+Full mean 1.07, 99 % under 11.5, 483 of 129,600
    720p defaults           mean 0.67, 99 % under 5.9, 0 of 57,600
    720p selfie Three+Full  mean 0.85, 99 % under 8.0, 116 of 57,600
    NTSC selfie Three+Full  mean 1.05, 99 % under 6.5, 8 of 10,800
    1080i selfie Three+Full mean 1.50, 99 % under 15.8, 606 of 64,800
  The gap rule is what brought the busy cases down (720p selfie Three+Full was 2,206 cells out without it).
  Time: every row's list scan finishes; worst case 16.8 - 17.8 clocks a column against a budget of 22.5 (1080),
  23.8 (NTSC) and 27.0 (720p).
  scan.py (GHDL integer - signed): 0 files, 0 sites. dupin on the stock synthesis netlist: none at all.
  yosys emulate_transparency: 0. TOML pre-check passes.

Differences from the concept page
  - 8 remembered heights a column, not 12 (block RAM), chosen by the gap rule above.
  - Three levels on a busy picture is the hard case: the 8 heights fill, and a ring below a crowded edge can show
    a seam (the accuracy table's selfie rows).
  - Grow is stepped (Even + 7 settings) and widens the rings in straight pieces, not a smooth curve. Its top
    step at the default ring width leaves only two or three bands on the screen (a poster of the subject); with
    Rings turned up it is a set of rings again. Grow 1 only shows in open areas (more than 512 px from an edge).
  - Detail is four steps, not a continuous knob.
  - The picture sits 13 lines lower than the input and the top 11 lines are black.
  - The band edges are softened by the output's [1 2 1] filter (built in against HD HDMI bars).
  - Round shading is a 16-step table across the band, not a true cylinder.
  - The tone bend is live while the rings are 13 lines late, so the bend leads the rings by 13 lines; it holds its
    last sample over the last pixels of each line.
  - An eighth look (Ember) fills the Palette knob.
  - Level is limited to 6 - 94 % of the tone range, so there is always an outline; a flat or black input gives a
    flat screen.
  - Distances past 2,047 px are held (no screen is that far from an edge unless the picture is nearly flat).
  - Flow and Video are read without a jitter hold (to fit); Level and Rings keep theirs.
  - Three levels cuts at 7/16 and 7/8 of the way from Level to the brightest tone.

Resolution
  Distances are in real pixels and the band width is scaled to the raster's height, so the rings are the same
  size against the screen on every format. Cells are 4 px x 4 lines everywhere, so the outline is followed more
  coarsely on smaller rasters: 480 x 270 cells at 1080p, 320 x 180 at 720p, 180 x 60 a field at 480i.
  1080i and 480i / 576i: each field is its own picture (field_n is tied high), a field line counts as two
  pixels, and a cell is 4 px x 4 field lines, so the vertical detail is half that of a progressive frame.
  SD: pixels are not square, so the rings are about 10 % out of round. Grow's distances are halved at SD except
  the last (8 px, two cells, is the floor), so Grow 6 and 7 look the same there. The [1 2 1] and the 16-pixel bend
  steps are in real pixels. 720p uses the 1080 distances for Grow, so Grow reads a step weaker there.

Not yet known (needs hardware)
  - Steadiness under camera noise: the outline is a threshold, so noise at the cut moves the rings. Detail and the
    level run length are the levers.
  - Motion: the borrowed field is one field old, so rings below a moving edge lag it by a field.
  - Whether fine black and white rings in motion (Op, Rings high, Flow high) bar on HD HDMI: the [1 2 1] on Y, U
    and V and the 768 luma cap are built in. Next lever: a wider chroma filter.
  - The list scan's time on real line lengths (model: 17.8 of 22.5 clocks a column at worst).
  - The first field after power-up or a timing change is drawn from default settings.
