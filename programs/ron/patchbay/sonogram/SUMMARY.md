# Sonogram: a scrolling spectrogram of an invented melody

**v0.1.0 built 2026-11-29, not flashed.** Patchbay (wave 3). A heat-map spectrogram of a melody that a shift-register
sequencer plays through a slew limiter into a VCO: harmonic stacks stepping and gliding with the notes, wiggling with
vibrato, drum smears at intervals, the overtones fading upward, scrolling from right to left; the camera is painted
into it as spectral energy (a hidden image in the sound). Presets are hand-written placeholders.

## The patch

    clock (the scroll ramp; K1 Tempo, bipolar)  -> 16-step shift-register sequencer (minor pentatonic degrees)
    noise source (hash of the step number)      -> sequencer: one step re-rolled per bar, the roll kept a second bar
    sequencer CV -> slew limiter (P12 Glide)    -> VCO pitch;  K2 Pitch (coarse) -> VCO;  sine LFO (K4 Vibrato) -> VCO
    V ramp -> exponential converter (S7 Log) or the log of the straight ramp (S7 Linear) = the row's frequency
    row frequency - VCO pitch -> window comparators on harmonics k = 1 .. 13 (K3 Harmonics: count and slope;
        S10 Look: Heat = soft filled peaks with a skirt, Lines = thin traces)
    S8 Voice: Chord = a second VCO a third up (minor or major by the sequencer's degree), its own comparator bank
    note VCA: decay over each step, faster up the stack; staccato gap below P12 45 %
    formant band-pass on the row frequency (a slow triangle LFO, ~34 s) -> energy
    noise source -> VCAs gated by the sequencer's drum pattern -> kick (low), snare (full height), hat (top) (S9)
    camera luma -> 8-px cells -> vertical slew -> two horizontal slews -> log gamma -> dB level (K6) -> energy mixer
        (S11 Osc: a drifting diamond lattice in its place)
    energy (dB, 0 .. 255) -> heat colouriser (black, indigo, magenta, orange, white | cyan, blue, navy) (K5 rotation)

## What it draws

At the defaults: about twelve notes across the screen, each a stack of harmonic bands in the heat palette (white-hot
fundamentals in the lower half, orange and magenta overtones bunching and fading toward the top, a dim indigo skirt
filling each note's block), the notes stepping and swooping into each other with a 3-cycle vibrato that grows over
each note, noisy orange snare smears and a kick burst at the bottom every few steps, thin hat ticks at the top, an
indigo noise floor on black. The formant band (a brighter region on the stacks) rises and falls over ~34 s.

Motion at the defaults: the spectrogram scrolls right to left at 0.41 notes a second; the melody is the 16-step
pattern with one note re-rolled per bar (the change kept for the next bar too), so it never quite repeats; the
formant LFO breathes independently. Tempo at its centre freezes the scroll; left reverses it and replays the past
exactly (the melody is a function of the step number).

## Controls

| Control | Module | What it does |
|---|---|---|
| K1 Tempo | clock | bipolar, square law, +-8 deadband: scroll speed up to 3.6 notes/s; right = time forward (right to left), centre = frozen, left = reverse; 690 = 0.41 notes/s |
| K2 Pitch | VCO (coarse tune) | transposes the melody +-1 octave: the stacks slide down (fundamentals off the bottom, overtones filling the screen) or up (the lower third empty) |
| K3 Harmonics | comparator bank (count, slope) | square law: 0 = a pure tone (the fundamental line only), 560 = about eight fading overtones, 1023 = a rich buzz up to the top |
| K4 Vibrato | sine LFO (depth) | square law, 0 .. 40 pitch units (2 semitones): straight bars .. a zigzag lace |
| K5 Colour | heat colouriser | rotation of the colouriser wheel: centre = black ground with the heat palette; left = blue ground, dark stacks; right = magenta ground, white and cyan peaks |
| K6 Camera | camera VCA (in dB) | 0 % = the black-input picture exactly; 25 % = the brightest parts glow faintly; 50 % = the picture clear; 100 % (default) = bold |
| S7 Scale | V-ramp converter | Log (harmonics bunch up the screen) / Linear (evenly spaced harmonic combs fanning with pitch) |
| S8 Voice | second VCO | Single / Chord (a second stack a third up, interleaving) |
| S9 Drums | noise VCAs | On / Off (the smears and ticks disappear) |
| S10 Look | comparators | Heat (filled spectrogram, soft peaks, noise floor) / Lines (thin bright traces on black) |
| S11 Source | camera input | Video / Osc (drifting diamond lattice painted as energy) |
| P12 Glide | slew limiter (headline) | 0 % = crisp steps with gaps (blocks of horizontal bars); 50 % = swoops; 100 % = every note slides the whole step with arcs (whoops) and deep vibrato (the climax); default 41 % |

## Video

- **Video (default).** Camera luma, (Y >> 2) - 16, is averaged over 8-pixel cells, slewed down the screen (one pole,
  1/4 per line, one 12-bit state per cell in a block RAM) and across (two one-pole filters, 1/4 per pixel), through a
  three-segment log gamma, then lowered by a dB offset (1023 - K6)^3 / 2^22 (255 at K6 0 % .. 0 at 100 %) and mixed into
  the spectral energy as max(E, C) + min(E, C) / 8 with a little noise grain: the picture appears in the heat palette
  among the harmonic stacks, which stay clean. With a black input the patch gives its full picture.
- **Osc.** The shell's drifting triangle lattice, shaped to flat-topped diamonds (twice its swing, clamped), takes the
  camera's place: orange diamonds across the corners and centre.

## Engine

- **Per field (vblank zone, "no avid for 1024 clocks").** Glides (K2..K6, P12, 1/8 per field); knob decodes; seven
  squares / products on one serial multiplier (slope, vibrato depth, tempo, glide time, camera offset); the scroll
  time; the sequencer fill (16 steps around the window, four hashes a step); then two writers in parallel:
  - the harmonic writer (zone clocks 240 .. ~1270): 1024 entries of a dB energy table over the pitch distance above a
    voice's fundamental (252 units an octave), 248 - profile(|a - c_k| / half-width_k) - slope a - cutoff, with the Heat
    skirt; |a - c_k| / half-width by accumulation, a 256-entry profile ROM; written to two RAM copies (one per voice);
  - the pitch writer (zone clocks 240 .. ~4350): the melody's pitch for every 2 virtual px of the screen (1024
    entries): base + previous note + interval x ease(phi / glide time) + arc + vibrato, on one shared 12 x 10
    multiplier, four clocks an entry.
- **Per line.** The row's log frequency (Log: a DDA; Linear: leading one + 256-entry log ROM), the formant gain, the
  decay rate, the kick and hat bands and the noise row key, recomputed after each line's last use.
- **Per pixel (18 stages).** Time beam and pitch column; pitch table; table index = row frequency - pitch; two table
  reads; noise hash; loudest voice - decay + formant - gap; noise floor (Heat); drums; clamp; camera mix; colouriser.
- **Output.** As the shell: Y, U and V through two [1 2 2 2 2 2 2 2 1]/16 boxes with the per-line resync, luma 13/16,
  a vertical [1 1]/2 with the line above, the blanking gate.
- **Contracts.** Generated avid; one latency (C_LAT 24) in every mode; virtual 1080-line coordinates; colours in the
  hardware convention (U = Cr); drawn whites ~777. Every per-field engine starts at the field's zone.
- **Block RAM (23).** Harmonic tables 4, pitch table 4, heat colouriser 2, ease / arc 1, log / profile 1, vibrato 1,
  sequencer store 1, luma cells 1, box delay rings 4, line store 4. Every written RAM carries `no_rw_check`
  (0 transparency emulations).

## Status

- **Pin-skew placement (orchestrator, after the build).** HD HDMI re-placed for the encoder pin skew: router2 seed 1 (HSYNC +1.94 ns, data <= -1.16 ns, 76.03 MHz); the builder's own placement was outside the +1.0..+2.3 ns window. A plain rebuild gives the builder's placement again: re-run .heirloom_work/skew_tools/install.sh sonogram router2 1 hd_hdmi. Screen data: .heirloom_work/rb_sonogram/skew/.

- **v0.1.0 built 2026-11-29 with ROUTER1, all six configs on seed 1 (first build), not flashed.**
  Rebuild: `NEXTPNR_ROUTER="--router router1" ./build_set.sh patchbay sonogram` -> `out/rev_b/ron/patchbay/sonogram.vmprog`
  (460,066 bytes). router2 was not tried. dupin: 0 CARRY I0==I1, 0 duplicate LUT inputs.
- Post-route Fmax (the builder's last "Max frequency" line per config; every config passed on its first seed):

  | Config | Router | Seed | Fmax (MHz) | LC |
  |---|---|---|---|---|
  | HD Analog | router1 | 1 | 79.01 | 7,042 |
  | SD Analog | router1 | 1 | 85.29 | 7,027 |
  | HD HDMI | router1 | 1 | 76.03 | 7,037 |
  | SD HDMI | router1 | 1 | 82.62 | 7,020 |
  | HD Dual | router1 | 1 | 80.53 | 7,025 |
  | SD Dual | router1 | 1 | 68.71 (Fmin 27) | 7,018 |

  7,018 - 7,042 / 7,680 LC (91.7 %), 23 / 32 EBR. iceunpack OK x6; the packed config carries the new labels.
  HD HDMI's margin is 1.8 MHz (no pin-skew screening here).
- **Checks** (working files in `.patchbay_work/rb_sonogram/`):
  - `check.sh` clean; `scan.py`: 0 integer-minus-signed sites; standalone yosys: 23 SB_RAM40_4K, 0 transparency
    emulations (4,068 LUT, 2,848 FF).
  - GHDL 720p60, decimation 1, black input, every control at its default: **bit-exact with the integer model
    `imodel.py`** (0 of 917,444 compared pixels, rows 1 .. 719, differ; the tester's capture sits 4 px left of the
    generated avid, as in every shell program). `rtl_default.png`.
  - A later default frame (field 10): **0 differing pixels** against the model at field 10; 914,536 pixels changed
    against the field-3 frame (`rtl_motion.png`): the RTL scrolls exactly as the model does.
  - Both 480i fields (720 x 243, `--video-mode ntsc --decimation 1`): **0 differing pixels** against the model (rows 1
    on), at consecutive field counts. SD draws the same spectrogram with 9 notes across the 4:3 window instead of 12
    (`rtl_ntsc.png`).
  - Both 1080i fields (`--video-mode 1080i5994 --decimation 2`, 960 x 270, i.e. the top-left quarter of the virtual
    frame): **0 differing pixels** against the model (`rtl_1080i.png`).
  - Osc (`rtl_osc.png`) and selfie (`rtl_selfie.png`) frames checked by eye: Osc paints large glowing diamonds with the
    stacks still readable; the selfie at K6 100 % is recognisable (skulls, keyboards, the dark bear and its laptop) with
    the fundamentals and drums running through. The model's camera path is approximate (not bit for bit).
  - `thincheck.py` on the model (720p and 480i, 15 settings x 2 times): no single-row hard lines of 24 px or more.
  - `sheet.png`, `strip.png`, `camera.png`: control sheet, 8-frame motion strip (4 s) and camera strengths (selfie and
    bear.png at K6 25 / 50 / 100 %), all from the integer model.
- The first RTL (per-pixel pitch path with four multipliers, 26 stages) projected at ~8,500 LC; see notes.md, "Fit
  rounds", for the restructure (per-field pitch table) and the cuts.
- **Watch on hardware:** crisp moving vertical note edges at HD HDMI (the shell's conditioning is in; if bars show,
  widen the chroma boxes first). The zone engine needs ~4,350 clocks after the 1,024-clock idle test (NTSC has ~14,500).
  Never flashed: the hue of the heat colouriser is from the hardware-convention palette, not seen on a monitor.

## Cut / deviations

- **Chord has two voices, not three** (the spec's first cut): root and the third (minor or major by the degree).
- **The kick is a low noise burst, not a falling chirp**, and the snare one level over the whole height (no
  per-line slope): least-visible details cut to fit (the first engine projected at ~8,500 LC).
- **The sequencer is a pure function of the step number** (the 16-step pattern, the bar's re-rolled step, and the
  roll of the bar before), filled per field, instead of a stored shift register that mutates in place: reversing
  Tempo replays the past exactly, and a re-roll lasts two bars rather than for good.
- **K6 is a dB level, not a linear gain** (the energy mixer works in dB): 25 % shows the brightest parts only.
- **The vibrato rate is fixed** at 3 cycles a note (K4 is depth only); the vibrato grows over each note.
- SD shows a different stretch of time (no x offset: the window is 1440 virtual px from the scroll time) and the
  same frequency span; thin Lines traces are thicker at SD (4.4 virtual rows a line).
