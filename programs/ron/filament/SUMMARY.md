FILAMENT (programs/ron root)
v0.1.2 (2027-01-02): named settings.
  K4 Colour has 6 named settings (Own, Spectrum, Ember, Ice, Acid, Violet) instead of numbers; it starts on Own as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.1's, repacked (compared, identical).
v0.1.0 built 2026-12-22. From concept round 24 (five "next generation" video concepts), approved by Ron.
Concept page: https://claude.ai/artifact/UjN6g9NkKbZcLA59eb2e7B

v0.1.1: the first and last pixel of every line are as light as their neighbours. The output's [1 2 1] took black from outside the picture,
which made the outermost column on each side a quarter too dark; now the edge pixel is its own neighbour (p_out). Nothing else in the picture
changes: 0.1.0 and 0.1.1 compared in simulation, three presets at 720p60 and 480i, no other pixel differs.
Build of 0.1.1 (stock LZX, seed 10; 0.1.0 had seed 8. On it the HD HDMI input catches HSYNC, DE and the colour pins most nearly as 0.1.0 did). Everything further down is of the versions before.
  config           Fmax MHz   LC     RAM
  HD Analog         80.53      7,008  25
  HD HDMI           82.10      7,015  25
  HD Dual           78.83      7,128  26
  HD Standalone     82.34      6,903  25
  SD Analog         78.32      7,165  26
  SD HDMI           76.80      7,053  28
  SD Dual           76.56      7,242  29
  SD Standalone     79.69      7,058  28
  HD HDMI HSYNC pin skew -0.53 ns (good is above about -1.1).

What it does
  A curtain of up to about 750 threads of light hangs from the top of the screen. Working down the picture, every
  line pushes each thread toward the brighter side of the scene, two springs join it to its neighbours and drag slows
  it. Threads crowd into the lit side of a face as bright veins; with little drag they overshoot, cross and braid.

Controls
  K1 Threads   240 .. 750 (default the most). Fewer threads are fatter and brighter
  K2 Pull      how hard the light draws the threads (x 1/4 .. x 4, default 50 %)
  K3 Spread    how stiffly neighbours are joined (x 1/5 .. x 5, default 50 %): loose = sharp veins, stiff = broad waves
  K4 Colour    1 Own (the picture's), 2 Spectrum, 3 Ember, 4 Ice, 5 Acid, 6 Violet, by where a thread was hung
  K5 Drift     the curtain slides sideways and the pulses run; 0 is still (default 25 %)
  K6 Camera    camera strength (default 100 %); 0 = a plain hanging curtain
  S7 Pulses    light runs down each thread
  S8 Pull to   Light / Dark
  S9 Ground    Black / Paper (dark ink threads on warm paper, gathering where the picture is dark)
  S10 Hang     Loose / Hooked (threads keep returning to where they were hung)
  S11 Source   Video / Osc
  P12 Momentum 0 % threads stop where the light is, a likeness; 100 % they overshoot, cross and braid (default 60 %)
  Presets: Init, Fibre Optic, Ink, Likeness, Rope, Night Side.

Engine (one latency in every mode: processing_delay_clks 36; stage map at the top of filament.vhd)
  plan      60 x 34 cells of the scene's light through a contrast curve (about light ^ 1.5), eased from field to field
            (a cell stays put within 3 of 255); per line, the difference between neighbouring cells is the pull
  walk      two clocks a thread, one step a line, one line ahead of the picture. Place 11.7, speed 4.10 bits in block
            RAM; each thread is read twice, for its neighbours and for its own sum. Rounding is dithered by line. Spring,
            drag and pull come from the knobs once a field as powers of two, with a constant per raster, so 1080p, 720p
            and SD follow the same curves. 13 to 56 run-in steps in vertical blanking before the first line
  drawing   each thread leaves two dabs, each split over two pixels, in a pair of 8-bit line stores; then a log curve
  output    [1 2 1] / 4 on Y, U and V, luma held under 768, blanking gate, parity-locked avid

Build (stock LZX flow, router1, [firmware] seed 8 on every config, no fallback)
  config          Fmax (routed)   LC            block RAM
  HD Analog       79.81 MHz       7004 (91 %)   25
  HD HDMI         77.51 MHz       7008          25
  HD Dual         75.03 MHz       7132          26     the thinnest HD margin
  HD Standalone   78.11 MHz       6915          25
  SD Analog       77.64 MHz       7159          26
  SD HDMI         75.13 MHz       7059          28
  SD Dual         75.27 MHz       7240 (94 %)   29
  SD Standalone   74.05 MHz       7047          28     (needs 27)
  HD HDMI pin-skew reading at seed 8: HSYNC +0.06 ns, data -1.99 .. -0.18. Seed 1 also met timing but read -1.32 ns
  and stalled HD Standalone; seeds 2 - 7 read -0.11, -1.23, +0.38, -1.36, +0.41, -1.23.

Verification (fast compiled simulator of the RTL, not the GHDL image tester)
  Line stores alone against numpy: 40 lines of 1,536 random dabs, many in a row to one pixel, 0 wrong of 76,800, with
  colliding RAM reads poisoned. The step was first settled in an integer numpy model against the page's stills, then
  the RTL's pictures were compared with the stills by eye; RTL and model were not compared bit for bit.
  All 15 timing ids clean (width, latency 36, blanking, parity), five of them also with line lengths that wander.
  Every control at 0 / 50 / 100 %, all presets, Osc and moving footage looked at.
  Steadiness on a still, noisy scene (720p, share of pixels that change by more than 0.12 / 0.30 a field), once the
  auto level has settled, about 45 fields after power-up: with Pulses and Drift off 0.00 % at the default
  and at Momentum 100 %; with the pulses running Init 0.62 / 0.08 %, Fibre Optic 0.63 / 0.10 %, Likeness 0.71 / 0.10 %.
  While the level settles 3 to 7 % at Momentum 100 %.

Differs from the page
  751 threads at most, not 768. Bends sit a little elsewhere in the lower half at high Momentum. The brightest veins
  are a little less white. The picture's own colour is smoothed along the line only, so strongly patterned cloth shows
  faint level streaks. The Osc picture is the round's shared one (three slow lights), not the page's five balls.

Resolution
  720p looks the same as 1080p. SD has half the threads, each heavier, and shows the 4:3 middle. On the interlaced
  timings the walk takes one big step a field line, so very steep threads look slightly beaded; at SD the spring is held
  at its stable limit when Momentum is low or Spread high, and Hooked is a little weaker on interlaced SD.

Known
  - A change high in the picture moves everything below it; at 100 % Momentum on moving footage most of the lower half
    is in motion.
  - Turning K1 stretches the whole curtain while it glides (about a third of a second).
  - Hues were judged in the simulator only.
