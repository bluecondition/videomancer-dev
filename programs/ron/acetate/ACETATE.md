# Acetate: the brief (started 2026-12-06)

Ron, 2026-12-06: "something in the same style as hardline but now with full color and blending. symmetrical
geometry and layers that blend ... let's focus on the clean geometrical look. I want things that are visually
stunning but also clean, complex."

Acetate is coloured transparent film on a light table: theatre gels, animation cels, overhead-projector sheets,
stained glass without the lead. It keeps Hardline's discipline (one clean geometric idea per program, whole
screen, razor edges, played by hand) and adds full colour, built from translucent layers whose overlaps make new
colours. The slate and each program's status are in [README.md](README.md).

Flash from `out/rev_b/ron/acetate/<name>.vmprog`; rebuild one with `./build_set.sh acetate <name>`.

## What an Acetate program is

1. **One geometric idea**, symmetrical, filling the screen: no overlays or textures on top of it.
2. **Every shape is a film.** Each film has a colour, stored as a per-channel optical density. Two ways to see the
   stack, on S9 Blend:
   - **Gel** (subtractive, the default): stacking adds densities, and the light out is backlight x 10^(-sum D)
     per channel. That takes adders per layer and one exp table per channel at the end, then the RGB -> YUV
     matrix. It is order-independent: no sorting, no per-layer multiplies.
   - **Light** (additive): every shape adds coloured light on black, with a soft knee at the top.
3. **Razor edges**: coverage anti-aliased over about one pixel, so overlaps blend at sub-pixel edges. Nothing
   stair-stepped, no sparkle; where detail falls under about 2 px it fades to its average colour.
4. **Motion is allowed**, and each program moves by itself on its own control. No switch halts all motion.
5. **The camera bends or moves the geometry** (Ron's rule: never a one-to-one filter, always a representation).
   It is never shown as tone. K6 is the camera strength, default 100 %; 0 % = the clean figure = a black input.

## The control scheme (each program may re-read K1, K2, K3 and K5, and says so)

| Control | Function |
|---|---|
| K1, K2 | X / Y (figure centre or pan), or the program's own shape pair |
| K3 | period / size / count, exponential |
| K4 Colour | palette sets (each set = the colours of the films) |
| K5 | drift: bipolar speed with a deadband, moving by default (or the program's own) |
| K6 Camera | default 100 %; the camera bends or moves the geometry; 0 % = the clean figure |
| S7 Glide | Off / On; Off = zero easing |
| S8 | the program's own look-flip |
| S9 Blend | Gel (films on a light table) / Light (coloured light on black) |
| S10 Edge | Clean / Leaded (a dark keyline round every film edge) |
| S11 Source | Video / Osc |
| P12 | the headline gesture; 100 % is a designed climax |

## Rendering and hardware rules (from Hardline and CLAUDE.md)

- `program_type = "processing"` (the camera is read), with a blanking gate to Y 64, U = V = 512.
- A generated, hsync-parity-locked avid: the program draws its own colour (CLAUDE.md "The encoders get NO
  data-enable").
- HD HDMI output conditioning from the start: chroma [1 2 2 2 2 2 2 2 1]/16, luma [1 2 1]/4, luma scaled toward
  black. Crisp coloured edges in motion are exactly what bars.
- Drawn luma at most about 768. Author colours in BT.601 and swap U / V at the output (hwcolor.py).
- Geometry in virtual 1080-line coordinates, so SD, 720p and 1080p show the same picture.
- One latency in every mode; engines started per field; per-field arithmetic through one serial multiplier.

## The slate (concept round 4, 2026-12-06)

Ron saw five Acetate concepts with renders (`.ideas_work/src/frag4/`, `.ideas_work/out/d_<name>_*.png`):

| Concept | Picture | Ron's call |
|---|---|---|
| fountain | mirror-image ribbons of coloured film thrown up from the bottom on parabolic paths, crossing as they fall | Approve: built first |
| sierra | Ron's own idea: rows of overlapping see-through triangles, flat side down, climbing from the bottom, each row blending into the next colour | Maybe |
| stella | a Waldorf window star: kites of see-through paper overlapping their neighbours, so stars appear inside the star | Maybe |
| kepler | Kepler's nested Platonic solids as tinted glass on a light table, seen down the axis the five share | Maybe |
| trichrome | coloured shadows: a red, a green and a blue lamp shine through one perforated screen | Maybe |
