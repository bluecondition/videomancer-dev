# Titler — lo-res video character generator (v2.3.0)

## What it does
A 1980s/90s hardware character generator: two lines of 16 characters over
the input video, with the edge and panel treatments the period boxes were
known for. K3 is the "style button" — eight looks from plain ink through
drop shadow, black edge, hollow and emboss to a solid, half-tone or reversed
panel behind the whole block. P12 is a bipolar news-ticker Crawl: centre
holds the text still, either side scrolls it left or right, faster toward the
ends. K5 scales the type from small caption to full-height hero letters.
Outside Edit Mode K6 picks one of 16 stock messages.
Text is edited live on the front panel: in Edit Mode K5 walks a cursor over
the 32 cells, K6 picks the letter under it, K4 doubles as an erase-and-scroll
knob, and T11 centres each line automatically.

## How it works
Processing program, 7-stage pipeline. Physical pixels map to glyph pixels
through Bresenham-style position accumulators that advance by
`step = floor(2^16 / scale)`, so any integer scale is supported with no
multiplier in the pixel path — only a 32-entry step LUT.

**The font ROM returns a whole glyph per read.** 128 entries × 64 bits (8×8
pixels) in EBR, so rows `y-1`, `y` and `y+1` are all in hand at once and the
entire 3×3 neighbourhood costs a couple of OR gates:

```
dil  = row(y-1) or row(y) or row(y+1)
dil3 = dil or (dil sll 1) or (dil srl 1)
outline = dil3(x) and not self          -- black edge / hollow
shadow  = (row(y-1) srl 1)(x) and not self   -- drop shadow, SE
hilite  = (row(y+1) sll 1)(x) and not self   -- emboss, NW
```

Glyphs occupy columns 1..5 of an 8-wide cell, so a one-pixel edge stays
inside the cell horizontally. Vertically it does not — the row above a
glyph's top row belongs to the cell above, holding a *different* character —
so each text line gets its own dedicated top-margin row. The block is 18
glyph rows: row 0 = line 0's margin, 1..8 = line 0, row 9 = line 1's margin,
10..17 = line 1 (row 7 of each cell is the blank inter-line gap). On a margin
row the pipeline fetches that line's character but forces
`row(y-1) = row(y) = 0` and `row(y+1) = glyph row 0`, which is exactly the
"one row above the glyph" the dilation needs. Without it every character
loses the top of its outline. At scale 8 an edge is 8 physical pixels thick —
the chunky look of the real hardware.

S6 collapses everything into a 3-bit pixel class (background / ink / black /
white / dimmed video / matte video) so S7 is a shallow mux plus the blanking
gate.

**The panel styles wrap only the lines that carry text.** The per-field scan
that feeds Justify also reports whether each line is non-empty, and the panel
extent follows: rows 0..18 for both lines, 0..9 for line 0 alone, 9..18 for
line 1 alone, nothing when the buffer is empty. Row 0 is line 0's outline
margin and row 9 doubles as line 1's margin and line 0's bottom pad, so the
padding stays proportionate whichever line is in use. The text's own vertical
centring is unchanged — clearing a line shrinks the mask, it does not move
the remaining line.

**All geometry is screen-relative.** A vblank sequencer derives, from the
runtime-measured active raster:

```
chars  = meas_w >> 7          scale at which 16 chars exactly fill the width
smin   = max(1, chars >> 2)   slider 0%
smax   = min(32, chars * 2)   slider 100% (~8 chars across — the climax)
scale  = smin + (Size * (smax - smin)) >> 10
cx     = (H Pos * meas_w) >> 10        text centre, active coordinates
cy     = (V Pos * meas_h) >> 10
v      = (max(0, |P12-512| - 24))^2 >> 10   crawl speed, 1/16 px per 1/30 s
P      = meas_w + 2*half_w                  wrap period
crawl  = (crawl -/+ v) mod P                above centre = leftward; v = 0: home, 1/4 per field
L      = cx - half_w + int(crawl), minus P if L >= meas_w
origin = L (horizontal), cy - half_h (vertical)   negative = off left/top
```

All the products run on **one shared serial shift-add multiplier** (10–13
cycles each) because per-frame cones are still fully STA-timed at the pixel
clock. The crawl lives entirely in the sequencer — the pixel path and its
7-cycle latency are untouched. `L` stays in `[-2*half_w, meas_w)`, so the
text leaves one side completely before it re-enters the other; at hero size
`P` reaches ~6000 px, so these terms are 14/15 bits wide.

A negative left edge preloads the horizontal accumulator with `|L| * step`,
exactly the value it would have reached walking from the true origin. v2.1
used `|L| / scale` by repeated subtraction, which drops the remainder — fine
for a static position, but crawling text would have jumped a whole glyph
pixel (up to 32 px) at a time while crossing the left edge. The vertical
preload is still the small divide (≤ 9 iterations). The sequencer then walks
all 32 cells recording the last non-space per line, which is what
Justify=Centre needs. Whole run is ~140 cycles against ~38 000 clocks of SD
vblank.

## Controls
- **K1 H Position** — text centre across the active width (50% = centred)
- **K2 V Position** — text centre down the active height
- **K3 Style** — Plain / Drop Shadow / Black Edge / Hollow / Emboss / Box /
  Half Box / Reverse
- **K4 Color/Erase** — Edit Off: 1 of 8 inks. Edit On: drag the cursor and
  blank every cell it passes. Leaving Edit Mode keeps the old colour until K4
  is actually turned (or a preset moves it).
- **K5 Size/Cursor** — Edit Off: screen-relative size, caption → hero type.
  Edit On: non-destructive cursor over 32 cells (line, column). Leaving Edit
  Mode keeps the old size until K5 is actually turned.
- **K6 Letter/Message** — Edit On: character code (0..63) written at the
  cursor. Edit Off: one of 16 stock messages, the top one being the greeting
- **T7 Edit Mode** — Off / On (enable cursor + writes)
- **T8 Background** — Video passthrough / Solid black
- **T9 Matte** — Off / On (text glyphs reveal incoming video)
- **T10 Font** — Default lo-fi 5×7 / Sci-Fi Bank-Gothic
- **T11 Justify** — Left / Center (per-line, rescanned every field)
- **P12 Crawl** — bipolar ticker scroll: centre (±24 deadband) = stopped,
  up = crawl left, down = crawl right; speed is quadratic, up to ~14.5
  units per 1/30 s, the same in every format. At rest the text glides home to
  H Position; while it moves the panel styles are a full-width bar

Presets (all load stopped except Init and Ticker): Init (the power-up
setting), Lower Third, News Bar (BREAKING NEWS), Hero Card, Video Fill (ON AIR),
Sci-Fi Emboss (NO SIGNAL), Ticker (MORE NEWS AT 11). The messages of the
presets are short enough to fit at their size, on 4:3 too; Hero Card keeps the
greeting, which at its size is wider than the screen.

## v2.3.0, 2026-12-31: approved changes of the published-set review
- **Stopped presets are never cut off**: with the slider in its deadband the
  crawl offset goes to 0 by the shorter way round, 1/4 of the distance per
  field (1/2 at 30 fields and below): SM_HOME0..2 in the vblank sequencer. The
  offset now has 7 fraction bits (was 4) so the glide and the 60-field steps
  stay smooth. The pixel path and the 8-clock latency are untouched.
- **Colour pickup**: `colour_follow`, like `size_follow`: Edit Mode clears it, a
  K4 move of more than 3 counts from the position held when Edit Mode ended
  sets it.
- **Messages on K6**: C_MSG_ROM, 512 x 8 in one block RAM (16 messages of 2 x 16
  characters; edit the strings in C_MSG_TEXT). A new K6 zone (4 counts of
  hysteresis, none at the ends) outside Edit Mode copies 32 cells into
  `text_buf` in vblank. In Edit Mode the reference zone follows K6, so leaving
  Edit Mode never overwrites what was typed. Power-up (K6 at the top) keeps the
  greeting. text_buf has one write port for the editor and the copy.
- **Full-width bar**: Box, Half Box and Reverse span the picture and stand still
  while the text crawls (`s_crawl_on`, once per field).
- **Bottom of K3 and K4**: once the knob has been moved, its bottom is Plain /
  White (the label index the firmware loads counts only until then).
- **Same speed in every format**: the crawl, the cursor's colour cycle and the
  underscore flash count in eighths of a 1080p30 frame; 1080p30 is unchanged.

Checks: 1080p30 power-up unchanged bit for bit; a stopped preset loaded after
100 fields of crawl lands exactly where it stands at power-up; typed text and
colour survive leaving Edit Mode. Latency 8, HSYNC in step. HD Analog 3,990
cells, 4 block RAMs, 86.8 MHz on seed 1 (89.2 on seed 2); HD Dual 4,079 cells,
77.0 MHz on seed 1 (83.1 on seed 2).


Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 86.79, SD Analog 90.03, HD HDMI 90.33, SD HDMI 93.48, HD Dual 76.98, SD Dual 81.33, HD Standalone 89.87, SD Standalone 87.72; HD HDMI HSYNC -1.78 ns.

## v2.2.3 — resolution scaling + label-index fix (2026-10-17)

Also folds in community v2.2.2's K3 Style / K4 Color label-index fix: the
firmware loads a labelled default as the label INDEX (0..7), so a register
value below 8 selects that label instead of the bottom zone ("Black Edge" /
"Yellow" opened as style/colour 0). Style is now registered in p_color_latch.
Defaults hardware-captured by the community defaults pass.
Build (v2.2.3, router2): HD Analog 81.31, SD Analog 77.59, HD HDMI 84.75
(seed 2; seed 1 missed), SD HDMI 80.76, HD Dual 82.24, SD Dual 77.78 MHz;
4010–4039 LC, 3 EBR. The v2.2.2 build numbers below are the scaling-only build.

Size and layout now run in virtual 1080-line units from the video timing ID
(`registers_in(8)`), so the text is the same size relative to the screen
HEIGHT in every mode and glyphs keep their shape. Before, the Size range came
from the measured width (`chars = meas_w >> 7`: 1..10 at SD, 2..20 at 720p)
and one Bresenham step served both axes, so 480i glyphs were ~2x tall and
narrow. Now:
- the Size range is the 1080p one everywhere (glyph pixel 3..29 virtual
  units); positions and the crawl are fractions of the virtual width
  (1920 HD, 1440 SD = a 4:3 window) and height (1080);
- the horizontal accumulator steps `size_step * x-step` per pixel (1, 1.5,
  2), the vertical one `size_step * y-step` per field line (one serial
  multiply per field); the left/top edges are converted to pixels / field
  lines with one Q12 multiply each (exact at 1080p);
- no bottom-field offset: core_top ties `field_n` high on every input, so
  both interlaced fields render alike (SD is line-doubled); interlace is
  taken from the timing ID only.

1080p is bit-identical (sim diff 0 px); 720p matches 1080p (r 1.00), SD
matches the 1080p 4:3 crop (r 1.00, field_n tied high as on hardware).
Build (router2): HD Analog 79.61, SD Analog 82.38, HD HDMI 80.66, SD HDMI
78.00, HD Dual 77.03 (all seed 1), **SD Dual 88.79 on seed 2** (seed 1
stalled the router, timeout); 3996–4016/7680 LC, 3 EBR. HD Dual is the
marginal config: an earlier build of the same logic needed seed 2 there
(seed 1 73.98 MHz; a routing-bound data_in.avid -> hpos_acc enable path that
predates this change).

## v2.2.0
P12 became a real performance control: a bipolar news-ticker Crawl. Size
moved to K5, sharing it with the cursor the way K4 shares Colour and Erase.
The negative-left-edge preload became a multiply so crawling text moves
smoothly across the left edge. The edit write now lands one clock after the
knob edge (registered request, decoded from the registered cursor). The old
single-cycle cone ran from the edge compare through the cursor mux and the
32-way cell decode into the enables of all 192 buffer flip-flops. It was the
design's critical path, 12 ns of routing, and missed on 3 of 4 HD seeds once
Size became another consumer of the K5 edge.

## v2.1.0
Panel styles (Box / Half Box / Reverse) size their mask to the lines that
actually hold text, instead of always spanning two lines.

## What changed from v1.0.0 (and why)
Four of these were latent hardware faults no simulation would have shown:

1. **Blanking gate added.** v1.0 wrote ink unconditionally, and since the
   position counters ran through blanking a text block near the picture edge
   could paint into the blanking interval — rail-to-rail colour corruption
   over the whole frame.
2. **Palette U/V swapped at compose.** v1.0's palette was authored in
   standard BT.601, which renders with swapped hues on this hardware (red
   reads as cyan). Constants stay standard; the swap happens once, in S7, and
   only on generated colour — passthrough and matte are untouched.
3. **Vsync serration guard.** `frame_counter` and the vblank sequencer fired
   on every vsync falling edge; analog vsync serrates, so the cursor rainbow
   and the underscore flash would have run at several times the intended
   rate. Both are now gated on `saw_active`.
4. **Screen-relative placement.** v1.0 hard-coded a 4092-pixel span for the
   position knobs. On SD (858 clocks/line) that crammed all usable placement
   into the bottom ~20% of the knob; even HD only used the bottom ~27%.
5. **Vertical DDA advances on active lines only**, so interlaced fields stay
   in step.
6. **Drawn luma capped at 768** (was 940, which clips RGB and kills chroma).

## Status
**HW-validated** (v2.0.0 confirmed working on hardware). v2.1.0 adds the
line-aware panel extent; v2.2.0 adds the crawl. Neither has been flashed yet.
v2.2.0: 6/6 configs pass on seed 1 (HD Analog 86.4, HD HDMI 89.6, HD Dual
75.4 MHz; SD 81–93 MHz); ~3742/7680 LC, 3 EBR. There
is still room for a follow-up: vertical roll, a blink
attribute, more than two lines, or filling the 12 spare glyph slots (the
charset uses 52 of 64).
