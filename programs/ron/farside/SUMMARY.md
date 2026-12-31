# FARSIDE (v0.1.0 — the whole Moon as a turning globe)

**STATUS: HW-VALIDATED — flashed by Ron 2026-11-14: "it looks good".** (v0.1.0
as built; no RTL sim was ever run. Presets are still hand-typed placeholders.)
LUNA's sibling (Ron, 2026-11-14: "do the spinning globe version"). LUNA shows
the Earth-facing side at full detail; FARSIDE wraps the whole Moon on a
sphere that turns, so the far side comes round. Softer than LUNA: about 10
screen pixels per map cell at the default size, against LUNA's 6.

## What it draws

A globe of the Moon from NASA's LRO maps, turning about its vertical axis,
lit by a sun that swings round it (new -> full), with crater shadows along
the terminator, earthshine, an optional halo, and the live picture as the
sky or as the globe's own surface.

| | |
|---|---|
| K1 Size | disc radius, 12% .. 107% of screen height (default 37.5% = 3/4-height disc) |
| K2 / K3 Position | centre X / Y |
| K4 Relief | crater shadow depth at the terminator, plus a light emboss everywhere |
| K5 Turn | which face is toward you; one full turn across the knob (0 = near side), eased the short way round |
| K6 Spin | centre = still, the globe comes home to Turn's face; either way, 9 min .. 2 s per turn in every format |
| S7 Sky | Black / Video |
| S8 Surface | Moon / Video (the live picture lit as the globe's face; flat, not wrapped) |
| S9 Lit Side | Right / Left |
| S10 Earthshine | Faint / Bright (deep blue dark side, slightly warm sunlit side) |
| S11 Halo | Off / On |
| P12 PHASE | new moon -> full moon |

Differences from LUNA's panel: no Tone, no Orbit (Turn and Spin take those
knobs).

## How it works

Everything LUNA does (see `../luna/SUMMARY.md`): accumulator geometry in
disc radii, second-order t = xn^2 + yn^2, sqrt ROM for z, vblank sequencer
with a serial divider and multiplier, parity sub-banked bilinear, clean avid,
latency 8, virtual 1080-line coordinates. What is new:

- **Map layout for an upright globe (28 of 32 EBR):** albedo 256 x 80 x 4 bit
  (20), east-west slope 128 x 32 x 4 bit (4), sqrt ROM 1024 x 8 (2), asin ROM
  512 x 11 (2). Rows are sin(latitude), which is simply the screen line.
  Columns are longitude, which wraps, so turning the globe is one add.
- **Longitude per pixel:** asin(q), q = xn / (row radius). q is one more
  accumulator (26-bit, wraps; only its value inside the disc matters).
- **Per-line job in the horizontal blanking:** the row radius changes every
  line, so each line computes 1 / radius: integer sqrt of w = 1 - yn^2 (13
  clocks), divide 2^24 / root (25), then q's start and step on the serial
  multiplier (2 x 25). About 90 clocks from the line tick; the tick is 8
  clocks after the generated avid ends. SD NTSC has 138 clocks of blanking.
- **Pole rows** of the albedo are held (clamped), the slope map fades to zero
  there, so its wrap is harmless.
- Pipeline is 3 stages longer than LUNA's (asin address, ROM, fabric), so the
  accumulators run 6 pixels ahead; the first 6 pixels of a line repeat.

## v1.1.0, 2026-12-31: approved changes of the published-set review

- **Far Side shows the far side**: with Spin at its centre the globe glides
  home (1/16 of the way per field, the short way round) to the face Turn sets;
  before, whatever Spin had added up stayed for good (sequencer, `q_th`). My
  reading of the open question: it comes home, it does not hold. After half a turn of
  spinning, Far Side now shows the same picture as straight after power-up.
- **Earthshine** (light stage, `j10_ec`, `k11_vu/vv`): Faint is the old Bright
  (40 .. 255 of 255). Bright is new: 80 .. 255, with blue in the dark that
  passes through neutral to slightly warm in full light (only for Surface =
  Moon). P12 at 0 is no longer a black screen.
- **Turn goes the short way** (`f_glide_turn`): 14-bit wrapped difference.
- **Same speed in every format** (`p_class`: `s_rate5`, `s_rstep`; `q_th` has 3
  more bits): 4 / 5 / 8 / 10 eighths per field by the timing ID. The knob
  decode moved out of the sequencer into free-running registers. 1080p30 is
  unchanged: 9 min .. 2 s per turn (the old text gave the 60-field numbers).
- **Presets**: Moonrise, Crescent, Close Up added, Init first; eight in all.
- Checks: at 1080p30 the spin (K6 900) and Video Globe with Faint are identical to
  1.0.0 with Bright (d 0.00); power-up differs only by the lighter dark side
  (d 4.5). Turn 1023 to 0 is home at once instead of swinging round. All eight
  presets seen at 480p. Close Up stands at X Position 700, not the review's 300:
  there the lit half lay outside the picture.
- Size and speed (seed 3, as before): HD Analog 6180 cells, 28 RAM, 80.60 MHz; HD Dual 6314 cells,
  83.62 MHz. Seeds 1 and 2 on HD Analog: 78.26 and 87.67.
- Build (stock LZX flow on core 1.0.3, seed 3, 8 of 8): MHz HD Analog 80.60, SD Analog 77.71, HD HDMI 82.32, SD HDMI 82.70, HD Dual 83.62, SD Dual 84.08, HD Standalone 87.97, SD Standalone 85.06; HD HDMI HSYNC -1.88 ns.

## Files

- `farside.vhd`, `farside.toml`
- `farside_pkg.vhd` — the ROMs, generated by `make_pkg.py` (NOT a build hook:
  it reads the NASA maps from `.moon_work/src/`)
- `.moon_work/model_globe.py` — integer model of the RTL arithmetic
  (isqrt / divide / asin ROM included); renders 1080p / 720p / 480p.
- `.moon_work/globe.py` — the float look mock-up.

## Build

`NEXTPNR_ROUTER="--router router1" ./build_programs.sh ron farside`

v0.1.0, 2026-11-14, **router1, seed 1 on all six**: HD Analog 83.8 / HD HDMI
81.1 / HD Dual 79.0 MHz, SD Analog 76.8 / SD HDMI 82.7 / SD Dual 84.8 MHz;
6352-6364 / 7680 LC (83%), 28 / 32 EBR.

Trial routes of HD Analog (2026-11-14): router1 seeds 1 / 2 / 3 = 83.8 /
79.0 / 81.6 MHz; router2 seed 1 = 70.5 MHz (FAIL). Use router1.

## Not verified

- No GHDL render (build-first rule). The integer model matches the float
  mock-up look; nothing has compared the RTL against the model.
- **A GHDL image sim cannot run this program faithfully:** the tester's fake
  horizontal blanking is 64 clocks and the per-line job needs about 100, so
  in sim every line would use a stale radius. Hardware has 138+ clocks.
- Sky = Video and Surface = Video are untested anywhere.
- Limb shimmer while turning: the map is squeezed hard at the edge of the
  disc and there is no mip-mapping. Only hardware will show whether it is
  visible.

## Resolution notes

- The first 6 pixels at the left screen edge repeat pixel 6. Only visible if
  the globe overlaps the left edge.
- The limb is softened over 2-4 pixels at 1080-line rasters and 1-2 pixels at
  720p / SD.
- SD (480i / 576i) has the least blanking for the per-line job: 138 / 144
  clocks against about 100 needed. It fits, with the smallest margin of any
  mode.
- Faint streaks converge on the poles (every column of the map meets there).
