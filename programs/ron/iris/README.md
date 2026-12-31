# IRIS

A perspective dot tunnel drawn as an eye: a large iris circle nearly filling
the screen, a dark pupil anywhere inside it, and hundreds of round dots on
spiral arms sweeping from the pupil to the rim. Dots are born as pinpoints at
the pupil edge and grow geometrically outward. The field is stretched between
pupil and rim, so an off-centre pupil squeezes the rings on the near side and
fans them on the far side, like a cone seen in perspective. Three transparent
layers (red, green, blue) draw the same field; SPLIT fans them apart with
distance from the pupil.

## v1.6.0, 2026-12-31 (Ron's answer: the camera in the dots, in place of Mesh)

- Switch 7 is now Dots: Plain / Video. On Video the picture under a dot sets how much of it is drawn, in all
  three colour layers alike (`vk`, `f_less`, stage P16 in iris_r3.vhd): Light takes off what the picture lacks to
  white, Ink takes off what it has above black, so dark places print. Luma counts twice (the dots hide half of the
  picture): black and white sit at 5 % and 64 % of the camera's range in Light, at 16 % and 75 % in Ink.
- Mesh is gone, with its lines in the sequencer program (useq.py). Its preset Honeycomb gave way to Dot Portrait:
  Dots on Video, 96 arms, 48 rings, full twist, small pupil, Flow, Full Bleed.
- With Switch 8 on Video too, the picture stands behind at half strength everywhere (`kq18` held at "01"). With the usual
  rule a half-lit dot would let the picture through in steps, and the dots would vanish in it.
- Two stages were added to the dots' path (`r16a`, `r16b`), so the picture in the dots lies within a pixel of the backdrop.
  They took the place of the two spare output clocks, so the latency is still 24. The backdrop's video now waits those two
  clocks in the block-RAM pair that used to delay the output, and lands where it did.
- With Dots on Plain nothing changes: checked against 1.5.0 (simulated, d = 0) at 1080p30 (power-up, Reference,
  Misregister, Vortex, Window, Ink over video), 720p60 (power-up, Sunburst, Window, Triad in Ink over video) and 480i
  (power-up; Window, which moves, 0.01).
- HD Analog 6,394 cells, 23 block RAMs; 88.1 MHz on seed 1, 86.7 on seed 2. LZX's latency check passes at 24.

## v1.5.0, 2026-12-31 (changes Ron approved on the review page)

- Twist uses its whole travel. The old formula (pitch angle x Arms x ring size) reached its stop, half an
  arm per ring, at +-34 % of the knob at the power-up counts. Now `T = ktd * 4380 >> 16` (useq.py, twist
  block): half an arm at both ends, whatever Arms and Rings are. New knob values for the same pictures:
  power-up, Reference, Window, Triad, Vortex 1023, Misregister 969, Sunburst and Honeycomb 512.
- For ramps on the knob: the twist table starts at -|T/2|, so both ends are the same lattice at the same angle, and
  `g_kt` glides on the difference modulo one knob travel. With Flow running mid-way through a ring the
  ends differ by a turn of the figure. Pictures left of centre are turned by up to half an arm against 1.4.4.
- Flow runs at the 1080p30 speed in every format. The sequencer's pass is longer than a frame except at the
  30, 25 and 24 Hz timings and 720p50: every other frame at 720p60, about every seventh field at SD
  (340,000 clocks a pass against the blanking clocks of a field). A step per
  pass was therefore right at 720p60 by luck and about 3.5 times too slow at SD. Now `flow_t` (iris_r2.vhd)
  counts the time once a field, in eighths of 1/4096 ring (112 / 140 / 224 / 280 at 60 / 50 / 30 / 24-25 Hz), and
  each pass takes what has gone by since the last one (`LDX FLOWT`). At SD the dots still move in about 8 to 9
  steps a second.
- "Init" is the first preset.
- Checked against 1.4.4 (simulated, d = 0): power-up, Vortex and Window at 1080p30 after 40 frames; power-up and
  every preset that stands still at 720p60 once the glides have landed; power-up at 480i. Vortex stands at the
  same place after 120 frames at 720p60 as after 60 at 1080p30.
- HD Analog 6,304 cells, 23 block RAMs; 92.4 MHz on seed 1, 89.5 on seed 2, 77.8 on seed 3.

Status: v1.4.0, HW-checked on 2026-10-11 ("it looks good"). v1.4 replaces
Switch 8's Glow with a VIDEO BACKDROP: the incoming picture takes the place of
the black (Light) or white paper (Ink) ground, with the dots on top. Presets
are still hand-authored -- recapture them from the hardware.

v1.3.0: v1.1 is HW-validated on HD HDMI (the arm-cut phantom line is
confirmed gone). v1.2 gave Split a designed top end (the RGB triad) and tried a
"living eye" under Flow (pupil breathing + saccades), which was rejected on
hardware and removed in v1.3. v1.3 also fixes a long-standing BOUNCE of the
ring stack when Pupil Size is swept up with the pupil off-centre (the lattice
anchor passed through the pencil's limiting point). Both are sequencer-program
changes only -- timing-closed, v1.3 not yet flashed. HD Analog and HD Dual have
never been viewed on hardware.

History: v0.6 fixed the artifacts found on HD HDMI
(stray dots down the left edge, arcs at the corners, arcs displaced across the
picture) and sharpened the dots. v0.7 answers the second hardware session:
the pupil knobs stop short of the dark extremes, Pupil Size now darkens the
rings themselves instead of masking them with a black disc, the outermost ring
dissolves as Flow pushes it through the rim, the Full Bleed transition is a
constant-rate dolly. v0.9 cures a seam of coloured hash beside the pupil (a
sampler limit, faded out from the conformal scale). v1.0 answers the third
session: pure white dots at zero split, red and blue edges at green's 2 px
quality, and Switches 7 and 8 repurposed as Fill (Dots/Mesh) and Edge
(Hard/Glow), since the video path they were reserved for does not fit.

## Controls

| Control | Label | What it does |
| --- | --- | --- |
| Knob 1 | Pupil X | Horizontal pupil position; centre of the knob = centre of the iris. Travel stops at 60 % of the iris radius: past that the near side of the ring stack is squeezed into a few pixels and goes dark. |
| Knob 2 | Pupil Y | Vertical pupil position. Knobs 1+2 steer the gaze and tilt the tunnel. |
| Knob 3 | Pupil Size | Pinpoint (the spiral winds into a singularity) to about 60 % of the iris diameter. It does not mask the dots: it puts them out one RING at a time from the centre outward. Every dot in a ring carries the same level -- the distance is measured from the ring's own centre, not from the pixel -- and the fade spans two rings, so only one ring is ever in transition. Because it acts on the dots' coverage rather than on the finished picture, the pupil goes white in Ink exactly as it goes black in Light. The ring lattice itself does not change with Pupil Size: the pupil grows over fixed rings (while the travel limit draws an off-centre pupil gently inward). |
| Knob 4 | Arms | Number of spiral arms = dots per ring, 6 to 96, always a whole number, with hysteresis so the count never flickers. |
| Knob 5 | Rings | Rings between the (reference-size) pupil and the rim, 3 to 48. Dot size follows the smaller of ring spacing and arm spacing. |
| Knob 6 | Twist | Bipolar with a centre dead zone. Centre = straight radial spokes; right winds clockwise, left counter-clockwise. The knob sets how far each ring is turned against the next, up to half an arm at both ends, where every dot sits halfway between its neighbours. Both ends are the same picture, and the knob glides the short way round between them. |
| Slider | Split | Fans the R/G/B layers apart, growing from the pupil outward (red leads, blue trails, green anchors, plus a small radial offset). Square-law weighted so the lower half gives fine control over subtle fringing. Below 3 % the three layers are exact copies, so the dots are pure white (or pure black in Ink) with no colour at their edges. The separation stops at one third of an arm, where red, green and blue sit evenly between each other's dots: a clean RGB triad with three times the dot count. From about 70 % that triad reaches the rim, and the rest of the travel grows the triad band inward until, at 100 %, the outer half of the iris is pure triad. |
| Switch 7 | Dots: Plain / Video | Video lights each dot with the incoming picture under it, so the subject appears made of dots inside the iris, fine near the pupil and large at the rim. In Light bright places light their dots and dark places lose them; in Ink dark places print and bright places stay paper. The dots stay white (or black) with the usual Split colours: only their brightness comes from the picture. The more Arms and Rings, the finer the picture. |
| Switch 8 | Backdrop: Solid / Video | Video puts the incoming picture where the ground was -- in place of the black in Light, of the white paper in Ink -- with the dots on top: out = dots + (video - ground) x k, where k is the ground's share of the pixel (1 between dots, 1/2 on a dot's anti-aliased edge, 0 under its core), read off the composite's own luma. So the gaps, the pupil and everything outside the iris become the picture; white dots sit solid on it in Light, black ink cores in Ink; faint colour fringes let it through like transparent light (Light) or tinted ink (Ink). With Switch 7 on Video too the picture stands behind the dots at half strength, and the dots read as brighter (Ink: darker) than it. The input is read live, so the picture sits about 20 px left of passthrough and the last ~20 px of each line repeat its last pixel. |
| Switch 9 | Light / Ink | Light = additive R/G/B on black (the reference). Ink = the same field as cyan/magenta/yellow transparent dots on white paper, multiplying down to black. |
| Switch 10 | Still / Flow | Flow streams the dots outward from the pupil (new pinpoints emerge from the pupil edge) and, through Twist, spins the field. The outermost ring fades out AS A WHOLE -- one level for the entire ring, walked by the flow phase -- over the ~2.4 s it takes to drift out through the rim, to black in Light and to paper in Ink. Straight spokes = pure outward flight. Still freezes where it is; at phase zero the rim is crisp. |
| Switch 11 | Framed / Full Bleed | Framed = iris at 94 % of screen height on a black (or paper) backdrop. Full Bleed enlarges the iris past the screen corners and the pupil travel with it. The change is a dolly of equal ratios per frame, 16 frames end to end. |

All knobs and the slider are glided (about 8 frames, first-order) so movement
is fluid without feeling detached.

## Reference image

Preset **Reference**: Pupil X 30 %, Pupil Y 55 %, Pupil Size
31 %, Arms 48, Rings 30, Twist +100 %, Split 32 %, all switches in their first
position (Light, Still, Framed).

Other presets: **Init** (the power-up picture), **Sunburst** (straight spokes, no split), **Misregister** (ink
on paper, big split), **Vortex** (full bleed, flowing, tight twist),
**Dot Portrait** (the camera picture in fine flowing dots, full bleed), **Window** (the reference over incoming video, flowing, full bleed), **Triad** (the reference at Split 100 %). The v1.2 Split curve is
stronger, so the older presets' slider values were remapped to keep the
separation they had. All presets are hand-authored; recapture them from the
hardware with `capture_preset.sh` once they have been dialled in.

## How it works (short)

The pupil circle and the iris circle are two nested circles, which form a
coaxal pencil with two limiting points, a (inside the pupil) and b (outside
the iris). The Möbius map w = (z-a)/(z-b) sends both circles to circles
about the origin, so in the w-plane the dot field is a plain log-polar lattice
(geometric rings, A dots per ring, twist = per-ring rotation), and because a
Möbius map preserves circles, every ring and every dot is a true circle on
screen at any pupil position.

Because the iris is fixed and centred, the screen is normalised so that the
iris is the unit circle. The two limiting points are then inverse in that
circle, so the map is the disc automorphism w = (z-a)/(1 - conj(a) z) and the
far point never appears: the denominator stays bounded everywhere on screen.
That makes both of the engine's inputs, z-a and 1 - conj(a) z, plain affine
functions of the pixel coordinates, so each is a simple accumulator with
constant per-sample and per-line steps.

The log-polar coordinates are smooth, so a line-rate engine evaluates them
every 8 pixels, one line ahead of the beam: one serial vectoring CORDIC
(three pipeline stages, time-shared between the two lanes) gives both
magnitudes and both angles; a per-frame log table already scaled to ring
units turns the magnitudes into the ring coordinate, and two small per-frame
tables turn the angle into the arm coordinate. There is no multiplier in the
engine. The pixel path runs a DDA between samples and one dot machine
evaluates the three colour layers in turn (each layer every third pixel, held
for three), looking the dot shape up in two per-frame tables; the anti-alias
ramp is scaled by the local conformal factor so dot edges are equally soft
everywhere, and capped for sub-pixel dots.

A blanking-time micro-sequencer (a small accumulator CPU with its program and
registers in block RAM) solves for the limiting point in closed form and
rebuilds the six per-frame tables across the following blanking intervals.
The iris maps to |w| = 1 exactly and the pupil's image radius has a closed
form, so no reference value has to be measured.

### One dot machine, three layers

The dot machine evaluates one layer per pixel on a four-slot schedule --
green, red, green, blue -- so green is refreshed every second pixel and red
and blue every fourth. Two things follow, and both were visible on hardware.
With the split at zero the three layers draw the *same* dots but sample them
at different horizontal phases, so their edges land on different pixels and
the dots wear a thin coloured rim; the sequencer therefore raises a flag when
the glided slider is under 3 % and red and blue become exact copies of green.
And at any split the red and blue crescents used to be chopped into 4 px
treads, because a held value is a staircase. Each colour layer now keeps its
previous evaluation as well, and for the two pixels after a fresh one shows
the midpoint of the two before showing the new value: a 2 px cadence with a
half step between, the same quality as green's own hold. Green is aligned by
taking its own previous evaluation, and the sync tap moves by two pixels so
nothing on screen shifts; at the first evaluation of a line the "previous"
value is seeded fresh so the line above's tail never leaks in. Two other
formulations were built and rejected: a linear ramp between evaluations
(smooth, but ~100 cells the part does not have, and it smears a 3 px crescent
into a gradient), and evaluating red at 2 px on even lines and blue on odd
with a line buffer carrying the other layer across (sharper still, but on
dots this small every boundary is curved enough that the alternating fresh
and stale lines read as a comb along every crescent). Beyond 2 px there is no
path: it would take a second dot machine, ~300 cells.

### The arm coordinate across the angle's cut

The arm coordinate is 16 bits: 16 arms of Q12 fraction. Where the CORDIC's
angle wraps -- its cut, a curve running out of the pupil -- the arm
coordinate jumps by a full turn, which in 16-bit storage is A mod 16 arms.
That is a whole number of arms, so the dot test is right AT the samples; but
the pixel-path DDA interpolates between the two samples straddling the cut
and sweeps linearly through those arms in 8 px, planting one phantom dot per
arm along the cut: a curve of spaced small squares out of the pupil, coloured
because each layer lands on its own pixel phase, indifferent to Split and
Twist, following pupil position and size, and with a dot count that changes
with Arms. It never showed at the default 48 arms or at exactly 32 -- both
multiples of 16 -- and the sim's knob value gives exactly 32; a real pot a
count off gives 31 or 33. The engine now counts cut crossings along each line
(angle quadrant 3 to 0 forward, 0 to 3 back) and adds that many times A mod
16 to the arm coordinate, which keeps consecutive samples continuous and
changes nothing modulo one arm. A mod 16 comes from the sequencer each frame.
Confirmed gone on hardware (2026-09-20).

### The resolution fade

The engine samples the lattice coordinates every 8 pixels and the pixel path
interpolates between samples with a DDA, so there is a limit to how fine a
lattice it can represent. Near the pupil the log-polar lattice crowds without
bound, and past about one ring per 8 pixels the DDA is interpolating across
structure it never sampled: the dots land in the wrong places and the field
breaks up into a thin, broken, many-coloured seam running out of the pupil
along whichever direction is locally radial. It does not respond to any
control, because it is a property of the sampler, not of the picture.

The cure is to fade the lattice out where it stops being resolvable, so it
ends rather than degenerating. The engine already computes the local
conformal scale for the anti-alias ramp, and f_bar's shift pins that number
to log2(ring units per pixel) exactly, so the test is a comparison against a
constant: full strength out to one ring per 8 px (rd 9), gone by one ring per
4 px (rd 10). That span is exactly one octave and lands on a power of two, so
the ramp between them is a plain slice of a subtraction the engine already
performs, and it rides to the pixel path in 8 bits of the sample word that
were already allocated and zero-filled.

Because the Möbius map is conformal, that one number covers both axes: rings
and arms crowd together by the same factor, so the arms need no test of their
own. That is not a convenience but a requirement -- a difference of the arm
coordinate could not supply one, because it wraps every 16 arms and the wrap
reads as a full-scale change, which blacks out a radial spoke: a seam of
exactly the kind being cured. Two earlier attempts, one thresholding the
ring coordinate's horizontal difference and one adding the arm coordinate's,
are worth not repeating: the first misses the plume above and below the pupil
entirely (the rings crowd along the line of centres, but the arms converge on
the pupil in every direction), and the second draws the spoke. The isotropic
form is also the cheapest of the three and the only one that stays off the
pixel path's critical timing.

The ring lattice is anchored at a reference pupil of 6 % of the iris
diameter. Shrinking the pupil below that reveals more inner rings (down to a
singularity); dilating it eats the inner rings, so a wide-open pupil leaves
only the outer band of large dots.

## Deviations from the brief (what was traded, and why)

Worked down the priority list from the bottom, as asked:

- **Video halftone (priority 5) was dropped until v1.6, which has it on Switch 7; v1.4 brought the video BACKDROP
  back on Switch 8 (replacing Glow), as a cheaper ground-replacement blend
  with no delay line. Before v1.4 switches 7 and 8 carried Fill (Mesh, until v1.6) and Edge.** The video path was re-attempted in v0.7 and measured
  rather than estimated. The cheapest form that keeps both -- the incoming
  luma attenuating dot coverage for the halftone, and a lighten/darken key
  (not a blend, which would need a multiply per channel per pixel) for the
  backdrop, reading the input live so that no delay line is needed -- costs
  205 logic cells. That is inside the 230 the device has free, but it is not
  inside the routing budget: the same netlist with the video in place routed
  at 61 to 73 MHz across six placement seeds, where the netlist without it
  routes at 70 to 83 and passes on half of them. At 97 % occupancy this
  design is congestion-bound, and 205 cells is worth about 6 MHz. Fitting it
  would mean giving up something else of comparable size -- the sub-pixel
  dot cap, the third colour layer, or the per-ring twist table.
- **Layers are evaluated at one third of the horizontal pixel rate
  (priority 3).** One dot machine serves red, green and blue in turn, so each
  layer's coverage is updated every third pixel and held. Vertical edges are
  exact; horizontal dot edges are quantised to 3 px. This was the cut that
  brought the design from 113 % of the device to something that fits.
- **Geometry is sampled every 8 px** and interpolated linearly in between.
  Within a couple of pixels of the pupil the log-polar field curves faster
  than that, so the innermost one or two rings of a pinpoint pupil can wobble
  slightly; everywhere else the error is far below a pixel.
- **The anti-alias ramp is normalised with about half a stop of error**,
  because the engine approximates the log of the conformal factor linearly in
  the mantissa while the sequencer uses the true log curve. Dot edges are
  therefore very slightly softer in some parts of the field than others.
- **Rings knob semantics.** "Rings between pupil and rim" is exact at the
  reference pupil size (6 %). At other pupil sizes the count of visible rings
  changes, because the brief also asks that dilating the pupil pushes inner
  rings out of existence and a pinpoint pupil winds into a singularity; both
  need the lattice anchored independently of the actual pupil size.
- **Pupil travel** is limited by the larger of the pupil and the reference
  pupil (6 %), and then to 65 % of what is left, which puts the maximum
  offset at about 0.6 of the iris radius. That is where the ring spacing on
  the near side falls to about 10 px; beyond it the near half of the picture
  goes dark, which is what the knobs used to run into at their ends.
- **Twist range.** The maximum useful per-ring rotation is half an arm
  spacing (beyond that the spiral aliases to the opposite hand), so the knob
  maps arm pitch angle and clamps there. Very tight whirlpools therefore need
  many rings relative to arms.
- **Split at maximum.** Three layers of kiss-sized dots cannot be fully
  separated on a lattice; at the top of the slider the layers are offset by
  more than a dot but partially overlap neighbours, giving the confetti of
  primaries with secondary slivers rather than clean isolated primaries.
- **Extreme corner.** With 48 rings and the pupil pushed to the very edge of
  its travel the ring density exceeds the table range (64 rings per octave)
  and saturates, so the outermost rings then sit slightly outside the rim.
- **The pupil ramp is a fixed two rings wide**, not a fraction of the ring
  count: making its width track the Rings knob would need a per-pixel barrel
  shifter. At 48 rings the pupil edge is therefore tight, and at 3 rings the
  ramp covers most of the stack.
- **Both fades are quantised to whole rings, on purpose.** The pupil's level
  is computed from the ring's centre rather than the pixel's own position, and
  the rim's is a single per-frame constant. A smooth spatial ramp was tried
  first and looked wrong: it shaded each ring across itself instead of putting
  rings out one at a time. The rim fade being phase-driven also matters for
  correctness, not just looks -- Flow carries the drawn band up to a ring past
  the rim, and it is the fade reaching full attenuation at the end of the
  phase cycle that stops dots being drawn outside the iris.
- **Green is refreshed twice as often as red and blue.** One dot machine
  serves all three layers, on a four-pixel G, R, G, B cycle: green carries
  most of the luminance and so most of the apparent sharpness, and gets a new
  value every second pixel; red and blue, which only carry the colour
  fringing, get one every fourth. Giving all three a value every pixel would
  need about 400 more logic cells than the device has free.
- **SD update rate.** The sequencer needs about 280 k clocks per pass and only
  runs during blanking. HD has enough blanking to finish in one frame; SD has
  about a fifth of that, so knob response at SD lags by several fields.
  Interlaced modes advance Flow on one field per frame.

## Source: iris.vhd is generated

`iris.vhd` is assembled by `gen/assemble.sh` from the four RTL parts in
`gen/src/iris_r1..r4.vhd` plus the ROMs (`gen/gen_roms.py`) and the sequencer
program (`gen/useq.py`, an assembler + emulator for the per-frame
micro-sequencer). Edit those and re-run `gen/assemble.sh`, never `iris.vhd`
itself. `IRIS_DEBUG=1` splices in `gen/src/iris_dbg.vhd` (report-only, for
sims) and `IRIS_DEST=<dir>` writes elsewhere so a debug sim and a real build
can coexist. The firmware build only globs `iris/*.vhd`, so `gen/` is never
compiled. `gen/newgeom.py` is the float validation of the fixed-iris geometry;
`gen/patch_video.py` is the 205-cell video halftone/backdrop attempt that did
not fit (v0.7). A sequencer-only change does not touch the netlist's logic and
reproduces seed-for-seed.

## Tunables (top of the sequencer program, useq.py, and iris.vhd)

- `FLOW_RATE` (Q12 ring per frame; 28 is about 2.4 s per ring at 60 Hz).
- Split curve `SPQ`/`SPL` (rim separation 0.50 s^2 + 0.17 s arm, Q11) and the
  TS-table clamp 1365 (1/3 arm, Q12) that makes the top end a triad.
- `FILL_Q16` (dot radius as a fraction of the kissing radius; 0.92).
- Layer offsets: red leads by +1 sep in angle and +1/2 sep in radius, blue
  trails by -1 sep and -1/4 sep (in `p_lat`, stage P7).

## Build notes

All six configurations meet timing (v1.4, 7551-7568 cells = 98 %, 20 block RAMs).
**v1.4 must be built with router1**: the video input alone costs ~120 cells (the
core's input video path had been pruned while Iris never read `data_in`), and at
98 % router2 passes about one seed in five while router1 passes about half; its
failures are router STALLS (a pass takes ~60 s, a stall never ends), so cap them:

    NEXTPNR_ROUTER="--router router1" SEED=1 SEED_MAX_RETRIES=10 MAKE_TIMEOUT=240 \
        ./build_programs.sh ron iris

HD Dual and SD Dual were landed by hand from parallel seed sweeps (make with
`SEED=<n> ROUTER="--router router1"` into `build/programs/ron/iris/rev_b`, then
`vmprog_pack.py --no-sign`), because the builder walks seeds one stall at a time:

| Configuration | Required | Achieved | Seed (router1) |
| --- | --- | --- | --- |
| HD Analog | 74.25 MHz | 77.12 MHz | 1 |
| HD HDMI | 74.25 MHz | 79.03 MHz | 1 |
| HD Dual | 74.25 MHz | 80.03 MHz | 17 (also 13, 15 pass) |
| SD Analog | 27 MHz | 82.96 MHz | 3 |
| SD HDMI | 27 MHz | 78.95 MHz | 1 |
| SD Dual | 27 MHz | 78.02 MHz | 1 |

v1.3 and earlier (router2, 95 %):
All six configurations meet timing (v1.3, `SEED=9 ./build_programs.sh ron iris`;
v1.2 and v1.3 changed only ROM / register-file contents, so every config
reproduced its v1.1 seed and frequency exactly; HD Dual walks seeds 9-13,
two of them router stalls, ~15 min, before passing on 14):

| Configuration | Required | Achieved | Seed |
| --- | --- | --- | --- |
| HD Analog | 74.25 MHz | 76.52 MHz | 9 |
| HD HDMI | 74.25 MHz | 78.11 MHz | 9 |
| HD Dual | 74.25 MHz | 75.95 MHz | 14 |
| SD Analog | 27 MHz | 73.14 MHz | 9 |
| SD HDMI | 27 MHz | 72.72 MHz | 10 |
| SD Dual | 27 MHz | 75.34 MHz | 9 |

HD Dual landed on the last retry of its seed run; 75.95 is a real pass but the
thinnest margin in the set. 7324-7349 cells, 20 block RAMs.

v1.0 as first flashed had a packing bug: the sample word was re-laid out for
the 6-bit fade but the pixel-side read of the anti-alias shift kept its old
bit positions, so the barrel saw a quarter of the true shift and every dot
went hard-edged (which reads as "sharper"), and the resolution fade, tuned
for anti-aliased dots, left hard 1-2 px dots aliasing beside the pupil as a
twist-dependent seam. Whenever the sample word, the tables or the barrel are
touched, check anti-aliasing DIRECTLY: the mean value of a dot's top/bottom
boundary pixel sits near half intensity with the 1 px ramp (~105-110) and
near 90 without it.

A twelve-seed sweep of HD Analog at this netlist passes 6 of 12 (best
87.97 MHz), the healthiest distribution the design has had. It got there by
paying for the layer smoothing with cells that were doing nothing: the DDA
accumulators carried 26 and 22 bits when only u's 20 and v's low 12 ever
reach the dot test -- the top bits fed only themselves, which synthesis cannot
prove dead -- and the sub-pixel cap had been dead logic since the resolution
fade landed. 7224-7264 cells, 20 block RAMs.

**Read the routed number, never the build script's checkmark.** On this design
the script's six seeds are close to a coin flip for the two hard HD
configurations, and when it runs out of retries it accepts the last attempt and
prints a green tick: HD Dual "completed" at 74.13 MHz, which is a MISS of the
74.25 requirement. HD HDMI "passed" at 74.28 MHz, inside the router's own
run-to-run spread. Both were replaced by sweeping placements against the
already-synthesised netlist (cheap: placement only) and rebuilding that one
configuration against the winning seed. Sixteen placements of HD Dual produced
four passes (68.0 to 79.6 MHz); seven of HD HDMI produced three (69.6 to 78.7).

Two mechanical traps in that workflow, both of which silently produce a
plausible-looking wrong answer:

- The placement estimate printed BEFORE routing is not the result, and on this
  design it is not even correlated with it -- HD Dual seeds 17 to 21 all
  estimated 76 to 81 MHz and every one of them routed at 68 to 72. Take the
  LAST "Max frequency" line, and only once the run has finished.
- Deleting the `.bin` does not force a rebuild. The bitstream is two derived
  steps from the netlist, so make reuses an existing `.asc` and merely re-runs
  `icepack`, yielding a fresh-looking file from the OLD seed. Delete the `.asc`
  too.

The resolution fade cost about 65 logic cells, which at this utilisation was
enough to close HD Analog out entirely: a twelve-seed sweep of the first
version failed on all twelve (67.9 to 73.6 MHz) with a critical path of 3.1 ns
logic against 10.5 ns routing -- congestion, where only removing logic helps.
Two things recovered it. Deriving the anti-alias shift's rounding from a
10-bit increment off the existing subtraction instead of a second 22-bit add
lifted the sweep to five passes in twelve. Computing the fade in the engine
rather than the pixel path kept it off the critical path altogether: the two
earlier per-axis formulations, which needed two 21-bit absolute values and a
compare in the pixel path, ran 165 cells heavier and routed at 55 to 60 MHz.
A cheaper formulation beat every placement-level remedy.

The design occupies about 95 % of the HX4K's logic cells (7256-7269 of 7680)
and 20 of its 32 block RAMs. At that utilisation place-and-route is routing-bound, so the two
things that actually bought speed were removing logic and freeing block RAMs.
The largest single win by far was sizing the microcode ROM to 1280 words
rather than 2048: that is three fewer block RAMs and it moved the routed
result from 62 to 74 MHz at the same seed. Adding pipeline stages made
timing worse, which is expected above about 90 % utilisation.

If more margin is ever wanted, trimming the sequencer program below 1024
words would free one more block RAM at no cost to the picture.

## Community port — fit for the stock SDK (v1.4.2, 2026-10-15)
- The stock LZX SDK builds 8 configs; its SD Standalone core is ~600 LC larger
  than HD. v1.4.1 packed to 8196/7680 LC there, 7886 on SD Dual and 7800 on HD
  Dual, so it did not fit even the dual configs.
- Bit-exact changes. Savings are packed SD Standalone LC, each measured by
  removing that one change from the build it was added to.
  1. **`no_rw_check` on the collision-free RAMs** (−202).
     - The RAMs: the sample buffer `sb0..3`, the sync delay `sd_ram` and the
       register file `rf_mem`. yosys was emulating read-before-write on each.
     - The pixel tables `tk_ram`, `t1_ram` and `t2_ram` have it too (−39).
       - For these, the T1/T2 writes land one clock later (`tw_we12`).
       - The pixel path's last read that reaches the picture can fall on the
         first table-write clock of a blanking interval; one clock later it
         never can.
       - `tw_addr`/`tw_d16` cannot change for three clocks after a TW, so the
         late write is the same write.
     - `tm/tv/ts` keep the emulation: the engine reads them for ~35 clocks into
       each blank, while the CPU writes them.
  2. **Lane line starts, one adder each** (−132).
     - `sya`, `lxb`, `lyb` were two adders, a 3:1 mux and the interlace shift
       mux.
     - Now they are `(ordinary line ? acc : start) + B`. B costs one 4-input LUT
       per bit (`f_lstep`): the step, the doubled step, the bottom-field half of
       the doubled step, or 0.
  3. **Multiplier step, one add/sub** (−113). The serial multiplier built a
     33-bit add and a 33-bit subtract and muxed them. Now it is one adder with an
     XOR operand and a carry-in.
  4. **Layer offsets, one adder each** (−50). `ul7`/`v7` take ± the split as an
     operand mux plus a carry-in.
  5. **CORDIC angle from a ROM** (−63, +1 EBR).
     - The three 16-bit z accumulators are gone.
     - Each stage shifts in its direction bits (the sign of y per iteration).
     - A 256-entry ROM (`zrom`) sums ±atan for d0..d7 at the stage-1→2 handover.
     - A 16-entry constant (`C_ZQ`) adds the last four terms on the final clock.
  6. **Merged AA ramp and alpha clamp** (−72).
     - `f_alpha(f_bar(d, rd))` is `clamp(d·2^(8−rd), −128, 127) + 128`.
     - It is now computed at P14 in one step: d's bits from rd−1 up must agree,
       then bit 7 flips.
     - There are no comparators.
  7. **Bit-test clamps** (−79). `e_u` is in range iff `e_ld`'s top `inve+1`
     bits agree. `e_rd` and `e_at` became sign and bit-field tests.
  8. **Constant compares as gate chains** (−80). `f_gec` is used for
     `xcnt > 16`, `hcnt > 100`, `aline > 50` and the four `vstep_base`
     thresholds. Each one used to be a carry-chain comparator.
  9. **Output pad in EBR** (−53, +2 EBR).
     - The two IO-align pad clocks for Y/U/V run through an EBR pair: write at
       `dcnt(0)`, read the other word.
     - The four sync bits keep their two registers.
  10. **Sample-buffer address = `eng_k`.**
      - The engine stores the word of sample k−3 at address `eng_k`, and the
        beam's reads add 3.
      - This drops the `eng_k − 3` subtract and the `< nsamp` compare.
      - Exact for any line under 4064 px.
      - Measured only together with items 6–9: that batch was −268 in total.
  11. **Small rewrites** (−35).
      - The octant unfold is one 18-bit add (±z + K, then the same 17-bit
        narrowing).
      - `e_vl` is replaced by a running sum formed at ph6.
      - `e_gs` needs only a 6-bit add.
      - 3·x is computed as 2x + x.
  12. **CORDIC shifter as a two-level log shifter** (−82). Shift by base + j
      is a `>>1` stage then a `>>2` stage, not a 4-way case.
  13. **Serial units read their operand in place** (−61).
      - The multiplicand is `acc` and the divisor is `rf_q`.
      - The CPU stalls inside MUL/DIV until the unit is idle, and nothing writes
        `acc`/`rf_q` in that time.
      - So the 48 copy FFs (`m_am`, `d_d`) went.
  14. **Chroma sums without self-added nets** (router1 livelock fix, +7 LC).
      - B−Y and R−Y lie in −255..255, so yosys merges their bits 9 and 8 into
        one net. The U/V sums therefore left a LUT with the same net on two
        inputs.
      - dupin.py finds one such cell in the v1.4.1 netlist, on U or V depending
        on the config. That is the router1 ping-pong trigger. Without this
        change, seed 2 livelocked router1 on HD Dual.
      - U/V now take the sign directly. Their low 8 bits come from an adder with
        the sign-extension folded into constants: U +112s; V +72s − (R−Y)(7:5),
        a 16-entry table.
      - Checked exhaustively over −255..255.
      - dupin.py reports 0 duplicate-input LUT/CARRY cells in all 8 configs.
- Proven bit-exact against v1.4.1: GHDL side-by-side, with knobs and switches
  changing mid-picture. 0 mismatches in every run:
  - 403 x 201 raster, progressive, 128 frames (all 32 switch combinations):
    10.37 M clocks.
  - 403 x 201 raster, field_n toggling every frame (interlace paths), 64 frames:
    5.18 M clocks.
  - 1003 x 201 raster, which runs one full sequencer pass per frame:
    - progressive, 128 frames (all 32 switch combinations): 25.81 M clocks;
    - progressive, 40 frames: 8.06 M clocks;
    - field_n toggling, 32 frames: 6.45 M clocks.
- Packed LC (stock SDK): SD Standalone 8196 → 7164, SD Dual 7886 → 6793,
  HD Dual 7800 → 6755. EBR 20 → 23 (24 on the dual configs).
- Stock build (router1): all 8 configs on seed 1 and on seed 2.
  - Own HD timing (core without the Sync Out generator), Analog/HDMI/Dual:
    seed 1 88.6/89.2/87.7 MHz, seed 2 89.7/90.7/79.7 MHz.

- **Source:** all of this, plus the earlier port edits (GPL header, author, IO-align pad), is back-ported into `gen/` (src parts + `gen_roms.py` for the CORDIC angle ROM); `gen/assemble.sh` reproduces iris.vhd byte-for-byte (md5 ab789863...).
- **Stock build:** seed 1 builds all 8 configs (seed 2 also). Own HD 88.6 / 89.2 / 87.7 MHz (analog / HDMI / dual).
- **HW-validated 2026-10-15** (Ron: "looks fine"). Originally flagged for checking: whole picture incl. interlaced sources and the video backdrop (no_rw_check on the sample buffers, sync delay and register file; tables written one clock later; EBR output pad).

## Resolution scaling (v1.4.3, 2026-10-17)
- **Interlace from the timing ID.** The core ties field_n high on every input,
  so the field_n-toggle detector never fired after the first frame: 480i/576i
  ran the engine at half the vertical step and the iris was twice as tall as
  wide. `ilace` now comes from `registers_in(8)` (0/8/1/2/10, decoded in
  `p_relay`). The old detector stays OR'd in: with field_n tied high it only
  fires at the first anchor after power-up (`anc_fld` starts at '0'), as it
  always did, which keeps 1080p bit-identical from the first frame.
- **Full bleed on SD measures the 16:9 corner.** The corner sum now reads
  `LDX CXV` in place of `LD cx`. CXV is `cx` (8 act_w) on HD and 16/9 of it
  (14.25 act_w) on SD, so CXV*cx is the squared half-width of the 16:9 frame
  at that height and a 4:3 SD screen shows the 1080p picture's centre at the
  same scale. LDX takes the same four clocks as LD, so the HD instruction
  stream, and every write time, is unchanged (the program differs in that one
  word).
- **720p tear.** The per-frame pass is ~340k CPU clocks. That fits the
  ~349k clocks of 1080p blanking but not 720p's ~281k, so a 720p pass ended
  mid-picture, found the request raised during it still pending and restarted
  at once, writing the flow phase and the twist table there (a horizontal
  tear that moved every frame; a debug sim showed passes starting at lines
  113, 282, 452). A request now expires when its vblank ends. A pass that
  ends in active video waits for the next vblank, so the frame-varying writes
  land in blanking. 720p60 updates every second frame, the same real-time
  rate as 1080p30; SD every ~10 fields (it was ~9). Behaviour where the
  pass ends inside a vblank (1080p) is unchanged.
- 1080p bit-identical (diff1080 0 px). `gen/assemble.sh` reproduces iris.vhd.
- Build (this repo, 6 configs):
  `NEXTPNR_ROUTER="--router router1" SEED=1 SEED_MAX_RETRIES=10 MAKE_TIMEOUT=300 ./build_programs.sh ron iris`
  -- all six on seed 1: HD Analog 90.65, HD HDMI 77.81, HD Dual 86.48 MHz;
  SD Analog 80.59, SD HDMI 80.45, SD Dual 85.68 MHz; 6585-6616 LC (86 %),
  23 EBR.
