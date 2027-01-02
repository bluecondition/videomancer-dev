PSI (programs/ron root)
v0.1.2 (2027-01-02): named settings.
  K4 Colour has 8 named settings (Heading, Own, Duo, Spectrum, Ember, Ice, Acid, Violet) instead of numbers; it starts on Heading as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.1's, repacked (compared, identical).
v0.1.0 built 2026-12-22. Concept round 24 (five "next generation" video concepts), approved by Ron.
Concept page: https://claude.ai/artifact/UjN6g9NkKbZcLA59eb2e7B

v0.1.1: the first and last pixel of every line are as light as their neighbours. The output's [1 2 1] took black from outside the picture,
which made the outermost column on each side a quarter too dark; now the edge pixel is its own neighbour (p_out). Nothing else in the picture
changes: 0.1.0 and 0.1.1 compared in simulation, three presets at 720p60 and 480i, no other pixel differs.
Build of 0.1.1 (stock LZX, seed 1). Everything further down is of the versions before.
  config           Fmax MHz   LC     RAM
  HD Analog         78.11      6,993  25
  HD HDMI           77.96      6,987  25
  HD Dual           78.83      7,107  26
  HD Standalone     81.26      6,950  25
  SD Analog         81.62      7,144  26
  SD HDMI           79.59      7,034  28
  SD Dual           79.31      7,233  29
  SD Standalone     84.78      7,103  28
  HD HDMI HSYNC pin skew -0.59 ns (good is above about -1.1).

What it does
  One wave of light runs down the screen, line by line, and the picture is the glass it has to pass through. Bright
  places slow it, so it bends round them, meets itself and draws fringes. Red is light travelling one way, blue the
  other. The camera picture is never drawn; it is seen only in what it does to the wave.

Controls
  K1 Wavelength  how fast the wave spreads, and the pitch of the ripples in Waves (default 49 %)
  K2 Lamp        near (strongly curved) .. far (nearly straight) (default 36 %)
  K3 Feed        how much the live picture lights the wave. 0: pure caustics; 100 %: faces come through (default 25 %)
  K4 Colour      1 Heading (red / blue), 2 Own (the picture's), 3 Duo, 4 Spectrum, 5 Ember, 6 Ice, 7 Acid, 8 Violet
  K5 Speed       lamp swing and ripples; 0 is still (default 25 %)
  K6 Camera      camera strength (default 100 %); 0 is the bare lamp
  S7 Lamps One / Two    S8 Show Waves / Light    S9 Slow in Bright / Dark    S10 Invert    S11 Source Video / Osc
  P12 Bend       0: hardly bent, the picture stays readable; 100 %: the wave breaks up (default 50 %)
  Presets: Init, Two Lamps, Negative, Caustics, Ripple, Line Portrait.

Engine (one latency in every mode: processing_delay_clks 112)
  wave    one stored line of complex numbers, 12 + 12 bits, stepped twice a line by leapfrog. Written with x = (-r, i, r,
          -i ..) every half step is the same sum, next = H x this - the one before, so plain truncation does not drift
          and no saturation is needed (peak about 1,350 of 2,047 in the model's control extremes).
  bins    960 of 2 pixels (1080p), 640 of 3 pixels (1080i), 640 (720p), 360 (SD); constants rescaled for each raster.
  glass   the plan, 64 x 32 (SD 60 columns), eased, read as a smooth quadratic curve; hold 3 of 255.
  feed    (light - |psi|^2) x feed, kept beside the wave and applied when the word is next read.
  Fragments and models in .psi_work; psi.vhd is written by .psi_work/make.py.

Build (stock LZX flow, router1, builder seed 1 on all eight, no [firmware] seed line)
  config          Fmax (routed)   LC            block RAM
  HD Analog       82.01 MHz       6989 (91 %)   25
  HD HDMI         86.22 MHz       6997          25
  HD Dual         79.23 MHz       7117          26
  HD Standalone   77.98 MHz       6940          25
  SD Analog       82.58 MHz       7142          26
  SD HDMI         83.17 MHz       7031          28
  SD Dual         81.31 MHz       7232 (94 %)   29
  SD Standalone   84.35 MHz       7092          28
  HD HDMI pin-skew reading at seed 1 (86.22 MHz): HSYNC -0.83 ns, data -2.28 .. -0.79.
  Size history: 7,722 LC at first, the one restructure gave 6,985. The first full build missed HD Standalone (72.55
  MHz); splitting the plan's multiplier and holding the control sequencer on one clock enable fixed it (same picture).
  Seeds 1-6 then passed on all four HD configs, except that HD Standalone seed 4 did not finish routing in 300 s.

Verification (fast compiled simulator of the RTL, not the GHDL image tester)
  The RTL's wave against the integer model, Init, one field, every bin of every line: 0 wrong at 1080p, 720p, 1080i,
  480i, 480p, 576i. The glass, the feed's light and the first line are taken from the RTL there, so those are checked by
  eye only. The 720p compare found a real bug (off 1080p the wave moved only on every other line), fixed.
  All 15 timing ids clean, five also with wandering line lengths: latency 112 (111 on some wandering runs).
  Steadiness on a still, noisy picture (720p; share changing by more than 0.12 / 0.30, field to field): Speed 0, 0.00 %.
  Default Speed: Bend 25 % 0.00, 50 % at most 0.34 / 0.00, 100 % at most 0.80 / 0.01, which is the lamp's swing.

Differs from the page
  Osc is three folded waves, not five balls. The lamp starts 40 lines nearer (no run-in). The faint back half of the
  ripples is left out. The glass is 64 x 32, not 80 x 45.

Resolution
  Same picture at 1080p, 1080i, 720p and SD. SD fringes are 2 of 720 pixels wide at the least, so coarser; at 480i and
  576i the bend is limited to stay stable, most at high Bend with high Wavelength. Both interlaced fields are drawn alike.

Known
  - The lamp swings in steps of one bin, so slow motion moves in small steps.
  - The first moment of a cut sends the fringes to new places at once: the wave keeps nothing between fields.
  - Hues were judged in the simulator only.

Review (2026-12-22, on the final source)
  - All seven page pictures, every control, six sizes and a walking figure looked at. The same input every field with
    Speed 0 gives identical fields (720p, 480p).
  - The top half of K1 Wavelength changes little in the Light view.
