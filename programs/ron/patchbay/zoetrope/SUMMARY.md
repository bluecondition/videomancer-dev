# Zoetrope: a phenakistoscope disc frozen by a strobe

## v0.1.1, 2027-01-02: named settings

- K5 Ink has 8 named settings (Red, Teal, Yellow, Blue, Magenta, Red Green, Green, Blue Magenta) instead of numbers; it starts on Red as before.
- The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
- The start is the first name, so the program itself did not change.
- The Ink names are the leading inks of each set on the cream paper. On the night paper the same sets print in their fluorescent versions, and Magenta there is closer to violet.
- First build with the stock LZX flow: the file now has the two Standalone versions as well (it had six).

Build (stock LZX flow on core 1.0.3, seed 1, 8 of 8): MHz HD Analog 88.51, SD Analog 83.93, HD HDMI 89.01, SD HDMI 89.53, HD Dual 80.78, SD Dual 86.87, HD Standalone 76.20, SD Standalone 89.86; HD HDMI HSYNC -0.92 ns. HD Analog 6637 cells, 26 block RAM.

v0.1.0 built 2026-12-04, not flashed. Patchbay set, from the 2026-12 concept slate (Ron picked it from the concept
renders; .ideas_work/out/b_zoetrope_*.png are the target). Presets are hand-written.

## The patch

    polar module      virtual-1080 coordinates about the disc centre -> one vectoring CORDIC (18-bit, at 1/16 of the
                      pixel rate) -> angle; log2 r by a serial normaliser + a 64-entry correction ROM ->
                      V = (log2 Rf - log2 r) x N ln2 / 2 pi (radix-4 serial multiply); angle and V interpolated
                      linearly to the pixel rate.  S10 Out feeds the same registers from two ramps
    sample & hold     U = N (angle - disc phase) -> frame f, u;  V -> ring k, v: square cells on a log radius.
                      The disc phase is held between strobes (K3 = the strobe's field divider, K4 = the slip a flash)
    pose              (f + strobe count) x cycles[ring] mod 8 -> one of 8 poses; a figure per ring (k mod 8):
                      run tables in block RAM (16 rows, 3 runs a row, run ends interpolated between rows)
    time ring         the camera's centre square box-averaged into 32 x 32 cells (column sums in one RAM), cut to 4
                      tones, one picture per strobe into a ring of 16 (four parity banks: bilinear reads);
                      windowed rings show them in round windows held upright (per-sector cos / sin table, four
                      small multiplies), slot = strobe count - age of the sector
    shutter (P12)     each run and window streaks backward along the rotation through a comb on the radius; above
                      half the comb's teeth also cut grooves round every ring
    compose           keylines, window rim, picture, figure layers, streak -> colour ids (block RAM) -> K5 ink set,
                      S8 paper -> palette -> output conditioning (chroma [1 2 2 2 2 2 2 2 1]/16, luma [1 2 1],
                      luma 13/16, blanking gate)

## What it draws

A cream-rimmed disc on near-black filling the screen height: slots round the rim, a dark ring of round camera
windows (each one strobe older than its neighbour, held upright, in three flat inks), a mustard ring of striped
balls, a teal ring of windows, a cream ring of moon phases, and a cream hub with a vermilion bullseye; at 1080p a
vermilion ring of small windows and a ring of pendulums also show inside the moons (720p draws the hub over them,
SD one ring more). Thin dark keylines edge every ring and window. At the defaults the strobe flashes 10 times a
second: every figure steps to its next pose in place and the windows march the last 16 camera pictures round; a
slow breath (Size sways a few percent over ~31 s, the lock slips a frame every ~20 s) keeps the disc alive between
flashes. With no camera (black input) the windows close and the dark ring prints its own runners.

## Controls

| Control | Module | What it does |
|---|---|---|
| K1 Frames | sample & hold (N) | frames to the turn: 6, 8, 10, 12, 16, 18, 20, 24 (stepped, hysteresis with the end exceptions); fewer = bigger figures and windows, fewer rings. Default 16 |
| K2 Size | polar module (Rf) | from the whole disc on its table (rim on screen) to a close-up where the inner rings fill the screen. Default 50 % |
| K3 Strobe | strobe divider | flashes a second, every 15th field .. every 2nd (4 .. 30 / s); default 700 = every 6th (10 / s) |
| K4 Speed | disc phase | bipolar with a deadband: centre = locked (figures run in place); either side the disc slips up to about half a frame a flash and the figures march round |
| K5 Ink | palette | eight sets of three print inks (stepped, hysteresis) |
| K6 Camera | time ring | the windows iris open with the level (0 % closes them and the dark rings print their own figures again). Default 100 % |
| S7 Gearing | sample & hold | Equal / Vernier: alternate rings turn a quarter frame round either way and creep apart by 1/N frame a strobe |
| S8 Paper | palette | Cream / Night (fluorescent inks on dark paper: its own table) |
| S9 Rings | compose | Toys / Film: every ring becomes a camera ring (windows on a ground of the picture's darkest tone) |
| S10 Polar | polar module | In / Out (the same cells from the H and V ramps: rows of square frames, a Muybridge plate) |
| S11 Source | time ring | Video / Osc (each strobe records a Lissajous knot at that strobe's phase, dark on light: the windows show a turning knot) |
| P12 Shutter | shutter comb | 0 % a razor strobe; rising, every figure and window drags longer, thicker streaks backward along the rotation; above half the comb cuts grooves round every ring, at 100 % the disc turns to grooves |

MAD between each control's 0 % and 100 % tiles (integer model, 240 x 135, steady bear ring; mad.txt):
K1 58.8, K2 87.6, K3 2.4, K4 23.9, K5 32.2, K6 21.7, S7 36.2, S8 54.6, S9 22.2, S10 68.8, S11 12.2, P12 25.8.
- K3 sets a rate, so a still tile cannot show it: 11 vs 34 changed fields a second at 0 % / 100 %, mean
  field-to-field MAD 0.62 vs 1.49 (k3rate.py).
- S11 only swaps what is inside the windows; flat black windows give 21.8, so content alone tops out near 22.
  Against a black input (what you see with no camera) it is 25.5.
Presets: Zoetrope (defaults), Marching, Grooves, Night Plate, Muybridge, Printed Disc, Film Vernier, Knot.

## Video

Once per strobe the capture takes the camera's centre square (the screen height square, about 34 x 34 source px a
cell at 1080), box-averages each cell's luma (column sums in a block RAM, rows summed as the beam passes), cuts it
to four tones at three fixed thresholds per mode (no auto-level) and writes the 32 x 32 picture into slot (strobe
count mod 16). A slot is live once any of its cells is above tone 0, so a black camera leaves the windows shut.
Windows show slot (strobe count - age) bilinearly, upright, in the ring's three inks plus its darkest tone.
Osc writes the knot instead (the same slot timing).

## Engine

- Per field: a microcoded engine (172 words, 16-bit, register file 256 x 16 in block RAM, one adder, a serial
  multiplier), started at every vblank zone: knob decode and glides, the strobe divider and count, the disc phase
  (held between strobes, K4 slip, the breath), per-N constants, the Vernier offsets, the Osc phase, and a 32-entry
  per-sector table (pose, window cos / sin) for the pixel path.
- Per sample (every 16 px): CORDIC angle and log2 radius, V by a serial multiply, the AA unit.
- Per pixel: interpolate U / V, frame and ring, slot age, sector table read, window rotation, figure run ROM, run
  coverage, window inside / rim, streak comb, grooves, bilinear time-ring read, keylines, colour id RAM, palette,
  output conditioning. 76 clocks latency in all modes; generated parity-locked avid.
- Geometry in virtual 1080-line pixels from the timing ID: 720p and 1080 show the same disc, SD 4:3 its centre
  1440 x 1080.

## Status

- **Pin-skew placement (orchestrator, after the build).** HD HDMI re-placed for the encoder pin skew: router1 seed 13 (HSYNC +1.49 ns, data <= -1.25 ns, 85.29 MHz); the builder's own placement was outside the +1.0..+2.3 ns window. A plain rebuild gives the builder's placement again: re-run .heirloom_work/skew_tools/install.sh zoetrope router1 13 hd_hdmi. Screen data: .heirloom_work/rb_zoetrope/skew/.

Built 2026-12-04 through the shared queue, router2 (the builder default), MAKE_TIMEOUT 900; HD HDMI then re-routed
with router1 and installed by hand. Post-route Fmax (the last "Max frequency" line per config):

| Config | Router, seed | Fmax (MHz) | Target |
|---|---|---|---|
| HD Analog | router2, 4 (seeds 1-3 missed) | 76.22 | 74.25 |
| SD Analog | router2, 1 | 72.60 | 27 |
| HD HDMI | router1, 3 (installed; the builder's router2 seeds 1-6 all missed, best-effort 70.88 on seed 6) | 83.04 | 74.25 |
| SD HDMI | router2, 1 | 67.03 | 27 |
| HD Dual | router2, 5 (seeds 1-4 missed) | 75.49 | 74.25 |
| SD Dual | router2, 1 | 67.05 | 27 |

6977-6997 of 7680 LC (91 %), 26 of 32 block RAMs; all six bitstreams unpack. vmprog:
out/rev_b/ron/patchbay/zoetrope.vmprog. router2 margins are thin on this netlist; router1 routed HD HDMI at
73.8 / 77.1 / 83.0 / 78.6 MHz on seeds 1-4 where router2 gave 69-71 (seed screen: .heirloom_work/rb_zoetrope/skew,
netlist kept there for the pin-skew screen). HD HDMI pin skew of the installed seed (hdmi_pin_skew.py): HSYNC
+0.01 ns, data -2.37..-0.57 ns -- outside the +1.0..+2.3 window, so it still needs the orchestrator's skew screen.

Rebuild: `./build_set.sh patchbay zoetrope`; HD HDMI will then probably miss under router2 again, so follow it
with `.heirloom_work/skew_tools/route.sh zoetrope hd_hdmi 3` (RT=router1, netlist in the skew dir) and
`.heirloom_work/skew_tools/install.sh zoetrope router1 3 hd_hdmi`, or rebuild with
`NEXTPNR_ROUTER="--router router1" ./build_set.sh patchbay zoetrope`.

Verification (GHDL against the integer model .patchbay_work/rb_zoetrope/imodel2.py, pdiff.py / pdiff_i.py):
- 0 differing pixels inside the picture at 720p60 dec 1 (default with a preloaded bear ring; true black input;
  S7; S9; S11 Osc ring; P12 100 %; selfie), 1080p29.97 dec 1 (default), 720p dec 2 (S7, S9, K1 and K5 at 0 and
  1023, Polar Out) and a dec 4 motion pair 30 fields apart (39 % of pixels change between them). The only
  differences are the 10 edge columns (the shell's generated avid: 7 blank px and the conditioning ramps; to col 12
  on lines that start on colour), the top 4 rows at dec 4 (the sim's 8-line vblank is shorter than the engine
  run; the real vblank is not), and one window during the field its slot is being captured.
- NTSC dec 1 and 1080i59.94 dec 2 (both fields, stacked): 0 inside the picture apart from that capture window.
- Capture: the RTL's ring writes for two complete captures of the bear equal the model's capture at CAPD 5.
- Engine ports, theta and V samples and the per-sector table match the model exactly.
- scan.py: # 0 files, 0 sites. dupin (the final hd_hdmi netlist): 0 CARRY I0==I1, 0 duplicate LUT inputs.
- thincheck (zthin.py, model raw output, 720p, fields 10 / 40 / 90): 0 one-row runs >= 24 px at the default,
  P12 0 % and P12 100 % (longest 9 px).

## Cut / deviations

In the brief's CUT ORDER:
1. Gears: CUT. S9 is now Rings Toys / Film (Film = every ring carries camera windows).
2. Far half of the streak: CUT (streaks reach back from each run; nothing ahead of it).
3. Ring 16 -> 8: NOT cut. The time ring holds sixteen pictures.
4. Vernier: kept, but not as true N +- 1 frames: alternate rings sit a quarter frame round either way and creep
   apart by 1/N frame a strobe (one adder on theta). The light rings' rims move with it.
5. Upright camera windows: NOT cut (per-sector cos / sin, four small multiplies).

Other cuts against the _hero frame: the mustard ring's gear teeth, the red rim mark, the hub's dot ring and the
track / bunting scenery; outlines on two figures; figure edges are binary coverage (stair-stepped on curves at
100 %); window rims are octagon-ish (max(M, 7/8 M + m/2): about +-3 % of the radius); window rotation in Q.3; the
Osc knot is drawn at cell resolution.

Deviations:
- With N >= 16 the age-15 window shows the slot being captured, so once a strobe it shows a half-written picture
  for one field (seen in the NTSC and 1080i sims as a few dark rows in one window).
- Resolution: 720p draws the hub over the two innermost rings (the vermilion ring of small windows and the
  pendulums) that 1080p shows, and SD draws it over one more ring; the rest of the disc is the same size and
  shape. The concept's hub is also smaller.
- The first 7 px of each line are black (the shell's generated avid), as in the other set programs.
- Cream reads greyish beside the concept (output luma 13/16).
- Output conditioning: unchanged in function, one bug fixed. The chroma box's per-line resync loaded 8 x neutral
  on the first active pixel and so dropped that pixel, leaving -(its chroma - 512) / 8 on the whole line. Any
  line that starts on a coloured pixel was tinted: SD always (the disc reaches the left edge), and HD at large Size
  and in Polar Out. It now loads 7 x neutral + the pixel. The same resync code is in the shell this program came
  from (heirloom / lozenge via tenbit / encoder), so other programs built on it probably have the same tint on
  lines that start on colour.
- S11 Osc 12.2 MAD with the bear and K3 2.4 (a rate): see Controls.
- A selfie at 32 x 32 cells in four tones reads as coloured blobs, not a face. The bear reads.
