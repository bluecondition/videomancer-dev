# Neonscape

Wireframe neon landscapes: the 1980s computer-graphics scene (grid floor, sun, mesh mountains, skyline, palms, a
car, clouds, birds, rain, stars), with gradients that roll in object by object. A proof of concept that grew out
of Outrun (Kinetic): more colour, crisp wires, many more objects, motion inside every object.

**Published as v1.0.0; v1.1.0 (2026-12-31) carries the approved changes of the review, see below.** History of the
earlier versions: v0.3.1 built 2026-11-18, Ron flashed v0.2.0.
v0.3.0 (Ron's notes from the hardware): controls moved (K3 = Fill, S7 = Sheen on / off, P12 = Horizon), sheen
fixed at the old knob's 75 %, the road no longer drifts in Drive, the grid is uniform to the horizon.
v0.3.1: the sheen's diagonal sweep restored (see "Status"), a spoiler on the car in both views.
v0.2.0 (same day, Ron's notes on the v0.1.0 renders): the cars redrawn as wire structures and the side view
un-squashed, the rain falls instead of rising, K3 = Sheen (was Horizon).

Build (stock LZX flow on core 1.0.3, seed 2, 8 of 8): MHz HD Analog 82.79, SD Analog 80.08, HD HDMI 86.66, SD HDMI 78.69, HD Dual 83.19, SD Dual 76.31, HD Standalone 83.77, SD Standalone 82.53; HD HDMI HSYNC -2.96 ns.

## How it draws

Every object is drawn the same way.

- Each pixel gets a **region ID**: 4 bits of object (also its depth: a nearer object has a higher number and owns
  the pixel) and 4 bits of facet.
- A **wire** is drawn wherever the ID differs from the pixel 1 .. 3 px to the left or 1 .. 2 lines above (one line
  store of IDs). Its colour is the wire colour of the nearest object among those neighbours. Hidden lines come for
  free, and a new object only has to produce an ID.
- A region is **filled** from its object's colour ramp when that object's gradient is switched in (K3); otherwise
  it is black, so an unfilled object in front of a filled one is a black cut-out with a bright outline.
- Colour: one table read per pixel (8 palettes x 32 entries: 8 ramps of 3 keys, 16 wire colours), then
  `c0 + delta x t`, so ramps are smooth with no dither. A wire's `t` is the sheen (S7), which lifts
  the wire toward white.

All geometry is in virtual 1080-line coordinates, so SD, 720p and 1080 show the same picture (SD = the centre 4:3).

## v1.1.0, 2026-12-31: approved changes of the published review

- **K3 Fill moves something almost everywhere.** The travel is shared in equal slots by the objects the scene has (`c_pres`, counted
  into `c_fp` in vblank states 56 .. 61). The line engine (states 40 .. 46) gives each object its rank `e_fc` and
  compares `(e_fc & e_dq) < c_fp`. `e_dq` = min(d, 384) + d / 8, so an object always ends inside its own slot,
  wherever the horizon is; sun, moon and clouds, which don't reach from 0 to 448 rows, are stretched over their slots
  (`e_dm`). The car now fills with the floor, and birds without clouds do too. To keep their looks: power-up and Sunset
  Drive K3 512 -> 400, Storm Ranges 760 -> 848, Tunnel Run 300 -> 505. Swept
  in steps of 40 and 50 at 480i in Palms, Tunnel, Ranges and Metro: the longest stretches where nothing moves are 500 .. 590
  in the tunnel (the floor's first 75 rows are the glow), 450 .. 510 in Ranges and 750 .. 800 in Metro; before, two
  thirds of the travel.
- **Birds and stars.** Birds are drawn at twice the size in the clouds' own cells (512 px) and 470 .. 533 rows up,
  clear of the hills (`_birds()` in neonscape.py, `C_BM`); no Sky has birds and the second cloud band, so they share
  that band's counter (`e_c2`). Stars are 8 px instead of 4.
- **The band under the horizon is a glow.** The merged part of the floor starts in the wires' colour and brightens to
  the horizon by the share of a cell a line covers (state 51: `l_zm`, `l_zt`; colour entry 26). The last gaps before
  it lighten from black (`l_zg`, new entry 29), so the row of black dashes is gone. Lanes run into the same colour, and
  no sheen is drawn where rows crowd together. In five schemes the floor's brightest colour was the grid's own, which
  gives no glow; they have a glow colour now (`glow` in the palettes: Laser, Arcade, Chrome, Toxic, Ember).
- **The camera lifts hills and towers in one piece.** An average down the picture for each column of 8 px (`cv_ram`,
  one block RAM, one step of 1/32 every 4 rows, above the horizon only) replaces the pixel's own brightness for the
  near range, the far range and the city; sky and floor keep the direct camera. The near range takes the lift in full
  up to 384 rows and a quarter above, so peaks stay peaks (507 rows at most, before: cut flat at 511). A tower takes
  its lift at its left edge and holds it (`c12_lift`). K6 = 0 or a black picture: hills as before.
- **Same speed in every format.** All motion steps in eighths of a 1080p30 step (`s_nst`: 4 at 60 fields a second, 5 at
  50, 8 at 30, 10 at 24 and 25), counted as single steps in vblank states 16 .. 31 into `c_te` (the clock), `c_zph`
  (flight) and `c_pane` (Pan), each with three more fraction bits. The glides keep their step per field. 1080p30 is bit for bit
  what it was before this step (d 0.0 against a build without it: Drive, Pan, both directions, Tunnel, Storm); at 720p60
  the picture after 60 fields is the old one after 30 (d 0.0), at 480i the same, at 576i after 48.
- **Knob bottoms**: K1, K2 and K5 read a small value as the label index only until the knob has first read a real
  position (`s_live1`, `s_live2`; K5's default is the first zone anyway).
- **Outer pixel columns**: the edge pixel is its own neighbour in the luma [1 2 1] (`s24_y`, `s_yd(7)`).
- Preset "Init" in front. README: P12 was described the wrong way round.
- HD Analog 7,150 cells, 22 RAM, transparency 0; latency 40 (33 + 3 pad + 4). `[firmware] seed = 2`: HD Analog 82.8, HD
  HDMI 86.7, HD Dual 83.2, HD Standalone 83.8 MHz (seed 1: 77.0 / 87.8 / 84.4 / 84.6). SD Dual is the fullest: 7,384
  cells, 26 RAM, 76.3 MHz on seed 2.

## Objects

Sky half (d = rows above the horizon):

| Object | How | What moves |
|---|---|---|
| Sky | vertical ramp over 508 rows | - |
| Stars | hashed 32-px cells, one in sixteen holds an 8-px star | twinkle |
| Rain | slanted 16-px columns, dashes of 96 rows in 256 | falls 24 rows a step (it rose in v0.1.0) |
| Sun | half-chord table, radius 256, centre 144 rows up | slits roll down the lower half |
| Moon | radius 128, off to the right; a second disc bites it into a crescent | - |
| Clouds, birds | span-coded sprites in lattice cells, one or two bands of clouds, one of gulls (gulls 64 rows tall, 470 .. 533 rows above the horizon) | drift; gulls flap |
| Far range | hashed polyline ridge, knots 64 px apart | contour lines flow downhill |
| City | hashed towers of 64 / 128 px; each has its own wire pattern (floors, bays, both, none); masts | lit windows climb |
| Near range | hashed polyline ridge, knots 128 px apart; a draped mesh: columns at the knots, rows at k / 8 of the local height (a 9-stage divide per pixel); lit and shaded slopes | mesh rows flow uphill |
| Palms | span-coded sprite, 256 x 384, three each side of the centre; ringed trunks | crowns sway |

Floor half:

| Object | How | What moves |
|---|---|---|
| Grid | a clean plane to the horizon: uniform cells, no level of detail (v0.3.0). Two divides per line (du = G / d, and du / d = how fast a line moves from one row to the next); lanes and rows are parity bits in the region ID. Where the lines get 4 lines apart the gaps between them lighten, and at 2 lines apart they merge into one glow that starts in the wires' own colour and brightens up to the horizon (about 75 rows at 1080p) instead of aliasing | flight (Drive) or sideways slide (Pan) |
| Road | the four centre lanes, a dashed centre line (Drive); a band near the bottom of the screen (Pan) | dashes run |
| Car | span-coded sprite drawn as a wire structure: louvred rear glass, panel seams (thin dark slivers, so they show in wire and in fill), crease lines, light bar, plate, exhaust, and a spoiler (v0.3.1): in the rear view a full-width blade above the roof with end plates, on struts down to the deck; in the side view a blade and end plate over the tail on a strut. Rear view 464 x 192 (Drive); side view 512 x 160 (Pan; it was 488 x 80 in v0.1.0). The side view's glass now fills the cabin under the roof (no frame): that freed the two spans a row needs for the strut | bobs; lights blink |
| Lake (S10) | the sky half mirrored (every sky object is a function of d), dimmed, with ripple gaps that widen with depth and a per-line wobble | ripples drift |
| Tunnel (Land) | the grid on both halves, the sun at its end | flight |

## Controls

| Control | Name | What it does |
|---|---|---|
| K1 | Land | Open / Hills (far range) / Ranges (far + near) / Metro (city) / Valley (city + near range) / Palms (near range, palms, road, car; default) / Strip (city, palms, road, car) / Tunnel (road, car) |
| K2 | Sky | Sun / Sun Clouds / Sun Birds / Dusk (sun, stars, clouds, birds; default) / Moon (+ stars) / Moon Clouds / Storm (moon, two cloud bands, rain) / Stars (+ birds) |
| K3 | Fill | the rolling gradient scale (on P12 until v0.3.0). 0 % = wires only. Turning up, each object's gradient wipes outward from the horizon, one after another; the objects the scene has share the travel in equal slots: sun or moon, sky, far range or city, near range, floor with the car, palms or clouds. 100 % = everything filled. Default 39 % |
| K4 | Speed | bipolar, centre = still (+-8 deadband). Drive: flight, up to 15 cells a second. Pan: sideways travel, palms fastest, far range slowest |
| K5 | Colour | Sunset / Miami / Laser / Arcade / Chrome / Toxic / Ice / Ember |
| K6 | Camera | camera (or Osc) strength, default 100 %. Three effects: it lights the sky ramp (the picture shows in the sky, even with the gradients off), bends the grid's rows (up to 1.8 cells), and lifts the ridges and towers (up to 236 rows), averaged down the picture so that a hill or a tower rises in one piece |
| S7 | Sheen | On / Off: the light that runs along the wires (see "Sheen"). Was the gradient kill switch until v0.3.0; K3 at 0 % does that now |
| S8 | Shade | Smooth / Sharp (every ramp cut to 8 hard bands) |
| S9 | View | Drive (first person, flying forward) / Pan (travelling sideways, parallax between the layers, side-view car) |
| S10 | Ground | Grid / Lake |
| S11 | Source | Video / Osc (a drifting triangle lattice) |
| P12 | HORIZON | the share of the screen above the horizon, 25 % (bottom of the slider, mostly ground) .. 75 % (top, mostly sky), glided (default 54 %) |

Presets: Init and Sunset Drive (both the defaults), Wire City, Storm Ranges, Mirror Lake, Tunnel Run, Beach Cruise, Chrome Poster.
Hand-written placeholders, to be replaced by captures from the hardware.

## Sheen (S7)

A wire's colour is lerped toward the palette's hot colour (white) by a pulse: a triangle 64 px long in every 256
of a phase. Fixed at what v0.2.0's Sheen knob gave at 75 % (Ron's pick); S7 switches it off.

- Sun, clouds, birds, far range, city and near range share one phase, x + y + 4 t: "/" fronts sweep across them
  together, every pulse shown.
- Palms, grid, road and car each read their own phase, and a table keyed by the pulse's number and the object
  lets about three pulses in five through, so they come and go.

| Object | Direction | Period |
|---|---|---|
| Grid | bands moving down, toward the viewer, 2 rows a step | 512 rows |
| Road | bands moving down | 256 rows |
| Palms, car | upright bands moving left, 4 px a step | 256 px |

- A grid wire only takes the sheen where the lines are well apart; over the glow a lane runs into its colour.
- A step is one thirtieth of a second (a field at 1080p30; the other formats step in eighths, see v1.1.0).

## Video

`program_type = "processing"`. The source is the camera's luma (>> 4, less 4) or the Osc lattice, smoothed along
the line by a one-pole filter (1/8) and scaled by K6 (4-bit gain). The sky and the grid's rows take it as it is; the ranges and the city take
the average down each column of 8 px (`cv_ram`, see v1.1.0). With a black input all three effects are zero
and the program is purely generative.

## Engine

- Per field (in the vblank zone): glides (fill, camera, horizon), flight and pan phases, layer scrolls. Drive
  holds the pan position and the floor's sideways phase at zero: until v0.3.0 whatever Pan had built up stayed
  applied in Drive, which pushed the road (and the palm gap and the range's valley) off the centre line or off
  the screen.
- Per line (52 clocks of horizontal blanking, started when the line's last pixel has left stage 1): the row's
  distance from the horizon, two 22-step divides for the grid, ten table reads (sun and bite chords, a sprite row
  for each of the two sprite slots), the ramp positions, the fill flags, each layer's start x.
- Per pixel (34 stages): a world-x counter per layer, loaded at staggered clocks so every object's bits meet at
  stage 14; merge (15); wire detection against the ID line store (16, 17); colour table and lerp (18 .. 23); glow
  (24); output conditioning.
- Glow: a wire's chroma is held over the 4 black pixels after it and the luma is delayed 2 px into the middle of
  that, so the wide chroma filter returns a 3-px wire at about 87 % saturation (it would be 37 % without) and
  leaves a faint coloured halo on black.
- Output conditioning as in Outrun: chroma [1 2 2 2 2 2 2 2 1]/16 (its delay line in a block RAM, resynced every
  line), luma [1 2 1]/4, luma 13/16 toward black, blanking gate, generated avid.
- Sprites are span-coded: a row is six x boundaries and seven 2-bit zones (4 table words), so edges stay crisp at
  any scale; a spare bit in each row is a crease parity, which draws a wire across the body there (the cars'
  creases, the palms' trunk rings). Art is drawn by `neonscape.py` (pure Python) into `neonscape_pkg.vhd`; `python3 neonscape.py
  --preview DIR` writes the sprite sheet.
- Block RAM (22 of 32): line tables 8, ID line store 8, colour table 3, chroma delay 1, luma delay 1, the camera's
  column averages 1.

## Resolution differences

- SD shows the centre 4:3 of the scene: the outer palms and the edges of the ranges are cut.
- Wires are 3 x 2 px at 1080p, 2 x 2 at 720p, 3 x 1 at 1080i, 1 x 1 at SD. On 480i a field line is 4.4 virtual
  rows, so mesh rows and slits are coarse.

## Known limits (proof of concept)

- Wires are not anti-aliased: shallow slopes show stair-steps (softened along the line by the luma filter only).
- Fill gradients run vertically only. A fill wipe ends in a hard horizontal cut.
- The camera lifts a ridge or a tower by the average of the picture above and around it, so the outline of a face
  shows in the sky and in the grid, not in the ridge.
- The city's lit windows show only when the city's gradient is in.
- In Drive the far layers do not move (they are at the horizon); only the floor flies. Pan moves everything.
- Sun, moon and car are fixed in x. The moon has no slits; the tunnel has no sky objects but the sun.
- The glow band under the horizon is where the grid's lines would be closer than 2 lines apart. Its depth is set
  by a bit test each for rows (state 51 of the line engine) and lanes (stage 14);
  one bit lower doubles the band, one higher lets the lines run on until they alias.

## Status

- v0.3.1 built 2026-11-18 with router2 (the builder default), `./build_programs.sh ron neonscape`.

| Config | Seed | Post-route Fmax | LC |
|---|---|---|---|
| HD Analog | 3 (seed 1 stalled the router, seed 2 missed) | 81.37 MHz | 7279 |
| SD Analog | 1 | 79.67 MHz | 7257 |
| HD HDMI | 1 | 75.17 MHz | 7258 |
| SD HDMI | 2 (seed 1 stalled the router) | 82.33 MHz | 7272 |
| HD Dual | 1 | 78.34 MHz | 7285 |
| SD Dual | 1 | 79.74 MHz | 7268 |

- 7,285 / 7,680 LC (94.9 %), 21 / 32 block RAMs. HD needs 74.25 MHz, SD 27. HD HDMI has under 1 MHz of margin
  on its one routed seed, and two configs needed a second or third seed: the design is at the limit. Anything
  added needs a matching removal, and a trim of 100 to 150 LC would make the build dependable.
- **v0.3.0's sheen bug** (0f5a0df, flashed by Ron): a scripted edit deleted the line that runs the sheen's
  diagonal phase counter, so the counter sat at zero. Everything on the shared sweep (sun, clouds, far range,
  city, near range) had no sheen, and the palms' and car's bands did not travel. The tools said nothing and the
  logic count fell (7,219 LC), which is why v0.3.0 looked smaller than it is. Found from Ron's report; a scan
  for never-assigned signals (`.neonscape_work/undriven.py`) now runs after every scripted edit.
- Earlier builds: v0.1.0 (f0cdb09) 7,094 LC; v0.2.0 (3c51646) 7,131 LC.
- Rendered in GHDL at 720p60 (decimation 1), hardware-hue previews in `.neonscape_work/prev/`. v0.3.1 (`i_*`):
  Palms and Valley wire-only, rendered with the sheen fix and before the spoiler. The spoiler was checked in the
  sprite sheet only (`.neonscape_work/art/prev/sprites.png`, decoded from the same table words the engine
  reads), not in an engine render. v0.3.0 (`h_*`): the clean grid, the tunnel, the horizon slider. Older
  (`b_*` .. `g_*`): the camera at 40 % and 100 %, the lake, Sharp, Pan, one NTSC frame. 1080p and 1080i were not
  rendered. The renders use a copy with the glides snapped (`.neonscape_work/simsnap`).
- Not verified: motion (every render is one still), the grid's glow band in motion and at 1080p, the road fix on
  hardware, hue on hardware.
- The glow band is heaviest in the tunnel, where the floor's and the ceiling's meet (about a fifth of the
  picture at 720p).
- A first version of the clean grid drew lanes and rows directly (a per-pixel width accumulator and two 20-bit
  compares): 4,559 LUT standalone, about 99 % full. The shipped one keeps the wire detector and only adds the
  second divide, a 24-bit crowding accumulator and the glow entry in the colour table.
- Tools: `.neonscape_work/sim.sh <tag> [--video IMG] [tester options]` (one render), `stat2.sh <dir> <tag>`
  (standalone size), `undriven.py <file.vhd>` (signals that lost their driver).

## v0.3.2: stock LZX SDK rebuild (2026-12-05)

- Latency 33 -> 36 clocks: 3 IO-align pad stages after the program's own output, so `processing_delay_clks` is a multiple of 4 as the stock LZX SDK requires. Video and syncs are delayed together.
- The architecture's process blocks are in a new order (`.sdk_switch_work/abc/perm_neonscape`, order p02 = 3 2 8 6 7 1 4 0 5): yosys abc9 crashed (`count_id` assert) on 5 of 8 configs with the original order on the stock SDK, even without the pad. Order doesn't change behaviour; it is the November neonbeach fix (CLAUDE.md, abc9 cell-order luck).
- Built with the stock LZX flow (SDK c995135, router1, all 8 configs, seed 1): HD Fmax 75.48 / 86.09 / 81.65 / 81.50 MHz (analog / HDMI / dual / standalone), max 7,240 LC. Not yet flashed on the new core.
