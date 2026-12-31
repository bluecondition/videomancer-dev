# Blacklodge — Twin Peaks Red Room

## What it does
Synthesises the Red Room from Twin Peaks: a crimson velvet curtain with rounded folds hangs over a cream-and-brown chevron floor that recedes in forced perspective. The curtain billows on slow travelling waves. The floor can walk toward or away from the viewer. Flicker adds random Lynch-style light bursts, and Key puts the input video on the floor.

## How it works
Two synthesised layers meet at a horizon.

**Curtain**
- A fold-phase DDA sets the fold density (K1).
- Two travelling triangle waves phase-modulate the folds. Their amplitude is pinned at the top of the frame and grows toward the bottom, which gives the sway.
- Fold shading comes from velvet sin² lerp LUTs, so ridges and creases are rounded.
- Each fold has a parabolic rounded bottom (hem LUT) that follows the swayed phase, with a drop shadow on the floor beneath it.

**Floor**
- A wavelength DDA grows linearly with depth (reciprocal LUT, interpolated per row).
- Rays mode: stripes radiate from the vanishing point and zigzag along their length. Rows mode: zigzag bands run across the floor.
- The stripe edges are smooth: each pixel gets the share of cream it covers, in quarters.
- K5 Walk offsets the row accumulator each frame, which makes the floor flow (same speed in every format).

**Shared**
- The vignette is always on. The Flicker gain scales luma (above black 64) and chroma together.
- No per-pixel multipliers on the hot paths except the gain stage. The apex × row-frequency product runs on a serial shift-add multiplier during hblank.
- `processing` program type, with a blanking gate on the output. An active-line counter with a saw-active vsync guard makes the frame height, horizon and vignette robust on analog sources.

## Controls
- K1 Folds — curtain fold density
- K2 Depth — fold shadow level (up = deeper, darker)
- K3 Width — chevron stripe width at the horizon (4–36 px at 1080p, scaled with the screen; smooth)
- K4 Apex — vanishing-point x
- K5 Walk — floor flow speed, −100% to +100% (centre = still, right = toward the viewer)
- K6 ViewHt — perspective growth (smooth)
- S7 Sway — Off freezes the drape in place, On billows
- S8 Chevrons — Rays / Rows
- S9 Brown — dark stripes near-black or saturated brown
- S10 Flicker — random light-flicker bursts
- S11 Key — input video replaces the floor and is lit like it
- P12 Horizon — curtain line height (top = curtain raised)

## Presets
Red Room (the original v0.1 defaults), Deep Velvet (walk + flicker), Alcove, Stage Lit (sway frozen), Vertical Weave (Rows, walking), Signal Floor (Key). These are hand-authored, not captured from the hardware.

Init is the power-up setting. Defaults were captured from the hardware on 2026-10-08: K1 288, K2 242 (781 since v1.1.0 turned the knob round), K3 632, K4 461, K5 736 (walking forward), K6 0. Switches and P12 are unchanged.

## History
- **v1.1.0, 2026-12-31** (approved changes from the program review):
  - K2 Depth turned round: `depth_off_s_r = 511 - K2`. Default 242 -> 781, presets 1023 - value (same look); Deep Velvet is 850, so its curtain has real folds.
  - S11 Key: the video takes the floor colour's place in stage 4 (`s3_key_*`, luma above black, clamped at black), so the hem shadow, the vignette and the flicker
    gain fall on it as on the chevrons. In the middle of the floor it is unchanged.
  - Smooth chevron edges (`ch_*`, `f_chev`, `C_MIX_*`): the phase of the row above runs beside this row's; |difference| + one pixel's step is how far the phase moves
    across a pixel, and the stripe bit of four points spread over that distance picks one of five steps from dark to cream. So a shallow edge is softened over as
    many pixels as its stair-steps are long; a fixed two-pixel softening left those steps standing. No delay added (still 8 clocks): the floor's phase starts four pixels
    ahead (`dx_start_r`). The first four pixels of a line repeat the same phase; the vignette has them at 3 % brightness or less.
  - Same speed in every format (`f_speed`, `speed_r`): sway, walk and flicker step in eighths of the 1080p30 step (4 / 5 / 8 / 10 for 60 / 50 / 30 / 24-25 pictures a
    second), with three fraction bits under the phases. Flicker: the same chance per second, and burst length and gain changes counted in the same eighths (0.32 bursts
    a second of 0.25 s in every format, checked in a model of the random generator). 1080p30 is as before, picture for picture.
  - Init preset first.
  - Against v1.0.3 at 1080p30 with K2 mirrored: power-up d = 3.0, Red Room 2.1, all of it at the chevron edges. At 720p60 the picture after 80 pictures stands where
    v1.0.3's stands after 40.
  - 5441 cells and 2 EBR on HD Analog, 5293 on HD Standalone. Fmax on seeds 1 / 2: HD Analog 97.5 / 98.1, HD Standalone 96.8 / 95.9 MHz.
- v0.1.0: original. Its vmprog is kept at out/rev_b/ron/_diag/blacklodge_v010.vmprog.
- v1.0.0 (2026-10-07): finalization, developed and tested as `blacklodge_diag`. Ron approved it for production. The diag vmprog is kept at out/rev_b/ron/_diag/blacklodge_diag_v020.vmprog; its source folder was deleted.
- 2026-10-08: defaults captured from the hardware; **FINAL** (signed off by Ron).
- v1.0.1: community-repo compliance (czartroniks ID, GPL header).
- v1.0.2 (2026-10-17): resolution scaling. The pixel and line counters run in virtual 1080-line units, stepped from the video timing ID (1.0 at 1080p, 1.5 at 720p; at SD 2.0 across and 1080/486 per frame line, so SD is a 1440-wide 4:3 canvas). Fold pitch, sway waves, hem bulge and shadow, horizon, apex, chevron width, the floor's per-row perspective growth and the vignette all follow. The per-row increments (row phase `freq_row × ys`, wavelength growth `step × ys`) run on the existing hblank serial multiplier, and the sway amplitude is line/32 in every mode (720p used to get ~25% more sway). Before this, 720p and SD had wider folds and chevrons, and the 128-line vignette never reached full brightness in a 243-line SD field. 1080p output is bit-identical (pixel diff 0).
- Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 97.51, SD Analog 88.02, HD HDMI 94.36, SD HDMI 96.07, HD Dual 91.75, SD Dual 89.85, HD Standalone 96.79, SD Standalone 95.75; HD HDMI HSYNC -1.54 ns.

## Build (v1.0.2, 2026-10-17, router2, base seed 1)
`./build_programs.sh ron blacklodge` (router2 default, seed 1; HD Dual landed on seed 2 inside the builder's retry loop).

| Config | Fmax (MHz) | Logic cells | Seed |
|---|---|---|---|
| HD Analog | 79.10 | 5270 (69%) | 1 |
| HD HDMI | 83.27 | 5272 | 1 |
| HD Dual | 81.97 | 5292 | 2 |
| SD Analog | 80.30 | 5269 | 1 |
| SD HDMI | 80.79 | 5276 | 1 |
| SD Dual | 86.18 | 5279 | 1 |

2 of 32 EBR used.

## Build (v1.0.0, 2026-10-07, router2, all 6 configs seed 1)
| Config | Fmax (MHz) | Logic cells |
|---|---|---|
| HD Analog | 85.39 | 5086 (66%) |
| HD HDMI | 85.32 | 5085 |
| HD Dual | 80.60 | 5098 |
| SD Analog | 82.75 | 5085 |
| SD HDMI | 86.33 | 5076 |
| SD Dual | 82.38 | 5102 |

2 of 32 EBR used.

## HW status
**FINAL v1.0.0, HW-validated** (signed off 2026-10-08). Defaults were captured from the hardware; presets are hand-authored.
v1.0.2 (resolution scaling) is timing-closed but not yet flashed; its 1080p output is unchanged.
