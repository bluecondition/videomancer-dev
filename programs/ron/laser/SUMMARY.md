LASER (programs/ron root)
v0.1.2 (2027-01-02): named settings.
  K4 Colour has 6 named settings (Fan, Own, Green, Fire, Ice, Duo) instead of numbers; it starts on Fan as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.1's, repacked (compared, identical).
v0.1.0 built 2026-12-21. From concept round 24 (five "next generation" video concepts): Laser was in the page's
left-out pile and Ron asked for it with the approved five ("build the approved as well as laser").
Concept page: https://claude.ai/artifact/UjN6g9NkKbZcLA59eb2e7B

v0.1.1: the first and last pixel of every line are as light as their neighbours. The output's [1 2 1] took black from outside the picture,
which made the outermost column on each side a quarter too dark; now the edge pixel is its own neighbour (p_out). Nothing else in the picture
changes: 0.1.0 and 0.1.1 compared in simulation, three presets at 720p60 and 480i, no other pixel differs.
Build of 0.1.1 (stock LZX, seed 1). Everything further down is of the versions before.
  config           Fmax MHz   LC     RAM
  HD Analog         81.35      6,579  25
  HD HDMI           80.53      6,584  25
  HD Dual           75.87      6,679  26
  HD Standalone     79.67      6,470  25
  SD Analog         75.87      6,716  26
  SD HDMI           79.41      6,615  28
  SD Dual           76.66      6,798  29
  SD Standalone     78.24      6,601  28
  HD HDMI HSYNC pin skew -1.42 ns (good is above about -1.1).

What it does
  The picture as a laser show. Every outline is drawn as one closed line of light, and a projector below the
  screen lights the smoke on the way to it: a fan of beams that start at the outlines and run back to their
  source. The camera picture itself is never shown.

Controls
  K1 Beams    beams in the fan, few and broad .. so many that they melt into smooth light (default 518)
  K2 Detail   how small a thing gets an outline: fine drawing .. a few big shapes (default 320)
  K3 Aim      moves the projector from one side to the other (default the middle)
  K4 Colour   1 Fan (a rainbow across the beams), 2 Own (the picture's), 3 Green, 4 Fire, 5 Ice, 6 Duo
  K5 Speed    how fast the fan turns and the pulses run; 0 is still
  K6 Camera   camera strength (default 100 %). Under half way the bare fan comes up, so 0 is a fan with no picture
  S7 Draw     Outlines / Raster (Raster: the picture as level scan lines of light)
  S8 From     Below / Above (Above: the beams start lit and every outline takes some light away)
  S9 Projectors One / Two (the second mirrors the first)
  S10 Pulse   beams light in turn
  S11 Source  Video / Osc
  P12 Power   line width, glow and how far the beams reach. 100 %: the whole air is lit (default 50 %)
  Presets: Init, True Colours, Green Raster, Searchlights, Two Fans, From Above, Fire Pulses, Crossed Raster.

Engine (one latency in every mode: processing_delay_clks 44; stage map at the top of laser.vhd)
  plan       a small eased grid of the scene's light and colour (80 x 45), the level automatically balanced
  outlines   d = light - plan, through two one-pole filters across and two down (each pair shares one multiplier).
             Where d crosses zero is a closed line. Distance to it = |d| / slope, taken as a difference of two
             logarithms, so a soft edge and a sharp one get a line of the same width.
  beams      512 beams a projector, 12 bits each, in block RAM. Going down the screen each beam takes the light
             of the strongest outline it meets and fades. One division a line and one adder a pixel say which beam
             a pixel is in; the second fan mirrors where the first one's line ended.
  output     smoke, colour, [1 2 1] / 4 on Y, U and V, luma held under 768, blanking gate, parity-locked avid.

Build (stock LZX flow, router1, builder seed 1, no [firmware] seed line)
  config          Fmax (routed)   LC            block RAM
  HD Analog       82.67 MHz       6584 (86 %)   25
  HD HDMI         81.77 MHz       6587          25
  HD Dual         79.10 MHz       6680          26
  HD Standalone   80.21 MHz       6468          25     seed 2 (stock fallback; seed 1 stalls in routing)
  SD Analog       80.21 MHz       6717          26
  SD HDMI         77.89 MHz       6611          28
  SD Dual         77.30 MHz       6786 (88 %)   29
  SD Standalone   75.87 MHz       6606          28
  HD HDMI pin-skew reading at seed 1 (81.77 MHz): HSYNC -0.37 ns, data -2.28 .. -0.38.

Verification (fast compiled simulator of the RTL, not the GHDL image tester)
  All 15 timing ids clean, also with line lengths that wander by a pixel: latency 44 (43 seen on some wandering
  runs), luma 64 .. 767. Every control at 0 / 50 / 100 %, all presets and Osc looked at on four ordinary scenes.
  Steadiness on a still, noisy picture (720p, Speed 0; share of pixels that change by more than 0.12 / 0.30):
  0.55 % / 0.00 % in Outlines, 0.00 % in Raster; 2.4 % / 0.01 % at the default Speed, which is the fan turning. Taken
  80 fields after load: for the first second or so, while the automatic level settles, it is about 6 %.
  The one restructure was used: 7,014 LC at first, 6,584 after the filters were shared in pairs.

Resolution
  720p looks the same as 1080p. SD: the outlines are a little heavier against the picture, and very fine beams
  (K1 near 100 %) melt into a smooth fan.

Known
  - Outlines sit at the border between lighter and darker than the surroundings, so a flat, evenly lit scene
    gives few of them; K2 low finds more, and more camera noise with them.
  - The first row of the picture is black and the second mostly so.
  - Hues were judged in the simulator only.
