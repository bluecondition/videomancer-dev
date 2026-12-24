# X-Y programs

Programs whose picture is drawn by the beam of an X-Y (vector) monitor or an oscilloscope in X-Y mode. Every active
video line is one time slot in which the beam draws one stroke; nothing is scanned.

| Program | Picture | Status |
|---|---|---|
| [hopf_xyz](hopf_xyz/) | Tenbit Hopf: the rings of the Hopf fibration, turning in four dimensions | v0.1.0 built 2026-12-23, 8 of 8 configs; simulated, not yet seen on a monitor |
| [bishop2_xyz](bishop2_xyz/) | Bishop II: the wireframe head, lit by a lamp that K3 carries round it | v0.1.0 built 2026-12-23, 8 of 8 configs; simulated, not yet seen on a monitor |

Flash from `out/rev_b/ron/xyz/<name>.vmprog`; rebuild one with `./build_set.sh xyz <name>`.

## Connecting

| Jack (1 V) | Signal |
|---|---|
| R | X, left to right |
| G | Y, top to bottom (0 at the top: invert the channel if the picture stands on its head) |
| B | Z, beam brightness (0 = dark) |

1. Set the Videomancer's **Analog Out to RGsB**. If the jacks stay dead after loading, switch Enc Test Patt on and off
   once.
2. Turn the monitor's brightness right down before loading, then bring it up slowly.
3. Set the X and Y gain so that the picture is as wide as it is high in units: rings must be round. The picture uses
   3 % to 91 % of the swing, so it sits a little toward the top left; move it with the position controls.
4. If the picture is folded into a narrow band or its brightness follows its shape, X and Z have changed places:
   switch **S7 Jacks**.
5. The HDMI output shows false colours. That is normal.

An input signal has to be there (it sets the line timing). HD formats give finer lines than NTSC or PAL.

## Shared blocks (copied into each program)

| File | What it does |
|---|---|
| `xyb_sync.vhd` | timing of the input; a generated avid with a constant hsync -> avid parity, so X and Z cannot swap from line to line; HDMI builds measure the parity and put the pair right by themselves |
| `xyb_beam.vhd` | soft beam: Z fades in and out over 64 clocks (32 at SD) while X and Y wait for it; fits the picture into the part of the square where a dark beam is really dark |
| `xgl_out_matrix.vhd` | the inverse of the encoder's colour matrix, by M. Rempes (GPL-3.0-only), with one change of ours: two sums are formed on an offset value. Same output bits (387,600 samples compared), but no LUT gets the same net twice, which had held up nextpnr's router1 |

The measurements behind all this are M. Rempes' `XYZ-OUTPUT.md`.

Rules learned for a beam program:

- Move the beam (load x, y) only while the output is blanked. A jump inside the active line gives a flash one clock
  long, because the two colour samples, X and Z, are sent on alternate clocks.
- 200 clocks to settle at HD, 128 at SD, and no light in the last 40 clocks of a line.
- A stroke runs in before its first point and on past its last one while the light fades. Then joints don't show.
- Step counts that are powers of two save the divider; a level trim evens out the brightness.
