# Tenbit: the brief (started 2026-11-25)

Onevolt started from analog modules: each program was one rack, and behaved the way that rack would.
**Tenbit starts from the computation.** Each program is one thing only a computer can do to a video signal
(iterate a map, recurse, keep state from line to line, search for a nearest point, project four dimensions,
fold a non-Euclidean plane), pushed as far as this FPGA will carry it at full HD pixel rate. Ron's words
(2026-11-25): "take it into the future. Explore how complex video synthesis can get on the Videomancer
platform. Video synthesis but digital and high definition, detailed, crisp, complex, futuristic. Include
options within each program for many different looks." The name is the Videomancer's own signal standard:
10 bits per component, 4:4:4, 74.25 million pixels a second.

Flash from `out/rev_b/ron/tenbit/<name>.vmprog`; rebuild one with `./build_set.sh tenbit <name>`.
The index is in [README.md](README.md).

## What every Tenbit program is

- **A machine, written down.** The SUMMARY opens with the algorithm, block by block: what is computed per
  pixel, per line and per field, what is stored and where. Every visible element traces to a line of that
  description.
- **K1 is Mode: a stepped 8-way selector** (Ron chose "switches + 8-way Mode knob"). Its eight positions are
  eight variants of the same machine (which solid, which rule family, which curve, which medium), each a
  designed picture, clearly different from the other seven. It is the one knob that clicks: the change is
  instant, the zones are equal eighths with edge hysteresis, and **the hysteresis must not cover the two ends**
  (a knob resting at 0 or at 1023 from power-up must select mode 1 or mode 8). TOML: `value_labels` with eight
  names and `initial_value_label` (see `programs/ron/damier/damier.toml`, K1).
- **K2-K5 are the machine's parameters**: a constant, an angle, a threshold, a scale, a position. They are
  performance controls, smooth over the whole travel, with two clearly different ends. No knob is an animation
  speed (Ron, repeatedly: "make K4 a performance knob rather than animation").
- **S7-S10 are four look flips that multiply.** Each is unmistakable at the default state of every other
  control. At the default Mode the 16 combinations are 16 different pictures, and the 8 Modes at the default
  switches are 8 different pictures. Nothing in the remaining 8 x 16 may be broken or dull (check a sample).
  One of the four is a palette flip.
- **S11 is Source**: Video (the camera) / Osc (an internal pattern fed into the same input, boldly enough that
  the flip is unmistakable). Default Video. `program_type = "processing"`.
- **K6 is the camera strength**, default 100 % (1023). 0 % is exactly the black-input picture. At 100 % the
  subject is recognisable (test with bear.png and selfie.jpg) and its edges stay clean. The camera enters as a
  parameter of the algorithm, per pixel or per cell (a recursion depth, a constant of the map, a wave speed, a
  rule choice), so the picture is redrawn AS the machine's own primitives, never laid over them.
- **P12 is the headline**, the control a performer would ride, with a designed 0 % and a designed 100 % climax.
- **It moves by itself.** At the defaults two or three internal slow modulators at unrelated, designed rates
  move the machine's parameters at modest depth, added on top of the knob positions. Motion is smooth,
  sub-pixel, per field. No switch freezes all motion.
- **Smooth and wide.** Apart from K1, controls change the picture continuously (Ron: "why do the controls seem
  so stepped / choppy"; "doesn't visually flip in a jarring way at 50 %"). Glide them. Where the machine is
  discrete or chaotic by nature (a rule number, a cellular automaton), the spec says how the control stays
  musical.

## The digital character to build in

1. **Exact and crisp.** Edges sit at sub-pixel positions and are drawn with about one pixel of coverage:
   no stair-steps, no blur. The shell's output conditioning (the anti-bar filter) softens single-pixel detail,
   so drawn lines and gaps are at least 2 virtual pixels wide and that is designed in.
2. **Detail to the pixel, never below it.** Where structure gets finer than about 3 pixels it fades to its
   mean (derive the fade from the local scale, see TECHNIQUES "Fade an undersampled lattice out at its Nyquist
   limit"). No aliasing shimmer, no accidental moire.
3. **Depth of structure.** This is what analog cannot do: the default frame shows at least three scales of
   structure at once, and a 100 % crop at 1080p still has something to look at.
4. **Deterministic.** No pixel noise. Randomness is a hash, patch-level, stable from frame to frame.
5. **Colour** (Ron chose "varied per program"). Each program has its own palette logic, stated in its spec:
   some dark and luminous, some bright and saturated like the Onevolt colourisers. Smooth 10-bit gradients,
   palette tables in block RAM, hardware colour convention (`.heirloom_work/tools/hwcolor.py`), drawn luma at
   or below about 768.
6. **Whole screen.** Structure covers the frame in deliberate tone areas. Not thin motifs on an empty ground,
   not "basic shapes put together".

Do NOT make: pixel noise, glitch, tearing, sync loss, or full-swing pixel-rate alternation in motion (1-px
checkerboards, 1-px stripes): on HD HDMI those trigger the thick bright bars. Keep the shell's output
conditioning exactly as it is.

## The bar

1. **Screenshot.** The default frame would pass for a still from a present-day generative or shader piece, and
   is striking enough that someone would ask what made it.
2. **Machine logic.** Every control is a real parameter of the algorithm, and behaves like it.
3. **Eight Modes, sixteen looks.** As above; none dull.
4. **Range and climax.** Each knob at 0 / 25 / 50 / 75 / 100 % is a smooth series with clearly different ends;
   P12 at 0 % and at 100 % are both designed.
5. **Camera.** Recognisable and clean at K6 100 %; exactly the black-input picture at 0 %; Osc is an
   unmistakable flip.
6. **Motion.** An 8-frame strip shows the machine moving coherently at the defaults.
7. **Model = RTL.** The GHDL render matches the integer model.
8. **HD.** One RTL frame at 1920x1080 exists and its 100 % crops are clean.

## Resolution

Same picture at SD, 720p and 1080p, from virtual 1080-line coordinates (timing ID in `registers_in(8)`).
HD is where the design is judged. Where a machine works at pixel pitch (automaton, worldline) the spec says
what SD does instead; every SUMMARY states plainly what differs at SD and 720p.

## Method and budget

The Heirloom method ([../heirloom/REBUILD.md](../heirloom/REBUILD.md)) from step 3 on, with a designed
prototype frame standing in for the photo; RTL on the phase-2 Heirloom shell (`../heirloom/lozenge/`, kept as
it is: generated avid, one latency, blanking gate, resynced output conditioning, virtual-1080 coordinates,
Source oscillator, vblank sequencer with the shared serial multiplier). The full agent brief is
`.tenbit_work/agent_prompt.txt`; each machine's spec is `.tenbit_work/prompts/<name>.txt`.

Tools (all take the set name first): `.kinetic_work/tools/check.sh tenbit <name>`,
`.kinetic_work/tools/sim.sh tenbit <name> OUT.png ...`, `.kinetic_work/tools/build_queue.sh tenbit <name>`.
Python with numpy and PIL: `.heirloom_work/tools/py`. Work dir `.tenbit_work/rb_<name>/`. Never /tmp.

Budget (revised 2026-11-26, after the first three builders measured the shell): at most about 7,250 LC (94 %) and 26 EBR, HD timing closed at the full 74.25 MHz, never touch
`hd_clock_divisor`. Complexity is the point of this set, but a program that does not close is worth nothing:
count the multipliers and the pipeline registers before writing RTL, and leave room, because the HD HDMI
bitstream is re-placed after the build (encoder pin skew) and that needs free cells. Every rule in the
repo-root `CLAUDE.md` applies.

**Measured, 2026-11-26.** On this shell the full-design cell count is about 1,440 + LUT + 0.71 x FF (standalone
yosys counts). The shell alone is 1,366 LUT / 1,232 FF and a slot sequencer about 807 / 491, which leaves an
engine only about 2,200 to 3,300 LC-equivalent. The specs were sized on paper with about twice that, so builders
may slim the shell: output conditioning as plain FIRs ([1 2 1] on Y with the luma scale, one chroma filter, the
hardware-proven minimum in the repo-root CLAUDE.md), one shared serial glide, their own per-field loop, and
fewer iterations, levels or bits in the engine. Each SUMMARY lists what was cut.
