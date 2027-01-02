MELTDOWN (programs/ron root)
v0.1.1 (2027-01-02): named settings.
  K4 Fire has 8 named settings (Lava, Sulphur, Coals, Plasma, Acid, Gold, Ice, White Heat) instead of numbers; it starts on Lava as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.0's, repacked (compared, identical).
v0.1.0 built 2026-12-28. Concept round 34 (contact sheet of crossbreeds: Caldera x Quartz), approved by Ron from one still. The still shows one look;
every control, the motion and the five other looks are the builder's.

What it does
  Everything bright in the live picture turns to melt: white-hot, with the scene's own shading. From each bright thing hangs a comb of drips, thick
  and yellow at the top, thin and red at the tip. The rest of the scene stays behind as dull dark rock with grain. The melt really runs: a drip grows
  down from a new bright thing at the speed of Flow, lumps of hotter, wider melt travel down it, and what a thing that moved away has shed runs on
  down and cools out. Nothing fades in place.

Controls (all the builder's; the still only fixes what 50 / 50 / 50 / Lava / 50 / 100 and Length 60 % look like)
  K1 Heat       how bright a thing must be to melt: .84 of the scene's white at 0 % (only the brightest lights), .60 at 50 % (the still), .16 at 100 %
                (nearly everything). The scene's white is found by the program (a gain that follows the brightest stretch of the picture)
  K2 Flow       how fast the melt runs: 20 .. 700 units a second (a unit = a pixel of the 1080-line picture), 160 at 50 %. At 0 % a drip of the
                still's length needs 25 seconds to grow
  K3 Cooling    where the colour changes on the way: 0 % yellow almost to the tip, 50 % even (the still), 100 % red just under the top
  K4 Fire       eight sets of colours, 1 .. 8: Lava (the still), Sulphur, Coals, Plasma, Acid, Gold, Ice, White Heat
  K5 Width      x .25 (threads) .. x 1 (the still) .. x 2.55 (the drips fill their columns and join into a curtain)
  K6 Camera     camera strength, 100 % at power-up. Toward 0 % the program's own scene melts in its place: four round lights on slow orbits, each
                with a tail of drips behind it
  S7 Heat From  Light / Dark: the dark things melt
  S8 Runs       Down / Up: the belt goes the other way, flames instead of drips
  S9 Rock       Rough / Glass: the scene behind as grainy rock, or smooth with its light squared (dark glass, the lights as glints)
  S10 Scene     Rock / Live: the scene behind as rock, or as the plain live picture in colour with the melt over it (with Glass: its light squared,
                half its colour)
  S11 Source    Video / Osc
  P12 Length    how far the melt gets before it is cold (headline). Every column has its own length between a shortest and a longest:
                70 .. 120 units at 0 % (stubs), 160 .. 496 at 60 % (the still), 500 .. 3,500 at 100 %: everything bright pours down the whole screen
  Presets: Init (the still), Curtain (Length 100 %, wide), Embers (Coals, threads, red early), Flames (S8 Up, fast), Icicles (Ice, Glass, slow),
           Shadows (S7 Dark, S10 Live, Gold).

Engine (one latency in every mode: processing_delay_clks 56)
  Shell of Burst (timing, input, Osc, own scene, processor, output). Everything is measured in units of a 1080-line picture.
  belt       the heat lies on a conveyor belt: 80 columns of 24 units (60 on 4:3) x 48 rows of 24 units, 8 bits, in block RAM. Every field the belt
             moves down by Flow; a row that leaves at the bottom comes back empty at the top. When the beam passes a row, each of its cells cools by
             (way gone this field) / (its column's length) and takes the scene's heat at its place if that is more. Cold melt cools slower than hot
             melt, so a dim source still gives a long thin red drip
  heat       the column's light (a sum of 16 samples a line), [1 6 1] / 8 across three columns, one pole down the lines (a sixteenth a unit), then
             a smooth step from Heat's level up: a drip starts only where the still's rule starts one
  column     one column every 12 .. 24 clocks, 15 stages, for the pixels of the next line: a straight line between the belt's rows above and
             below, the larger of that and this line's own heat (crisp tops, no wait), a lump added where melt is, Cooling's bend -> temperature;
             width = the column's own x shape of the temperature x Width, and its inverse. Two words a column in two small RAMs
  pixel      the words of the column and its neighbours: glow (straight lines between column middles), the drip (distance from its middle, edge to
             a quarter of a pixel, cooler toward the edge), the melt (smoothed light + the pixel's own light against Heat's level, laid on in 32
             steps with grain as dither, a mottle that streams with the flow) -> a step of temperature -> its colour from a table of 8 sets x 64
             steps; under it rock, glass or the live picture
  output     light to luma (white 767), [1 2 1] on Y, U and V, and at the HD timings the colour smoothed wider ([1 2 2 2 2 2 2 2 1] / 16, from
             Anthesis): red beside black is the largest colour step a picture can have
  levels     a gain on the light that follows the scene's brightest stretch: down at once, up slowly. In hardware, not in the processor, so a cut
             from a dark to a bright scene cannot flash
  processor  5,350 clocks a field, 314 words: time, knobs with holds and glides, the own scene's lights, the belt's step and the row that comes
             round, Heat's level, 16 classes of cooling a field with the remainder carried, Cooling's bend, Width, Fire
  RAM        belt 8, column words 2, column state 1, column constants 1, colours 3, mottle 1, picture rings 2, processor 2 = 20

Learned here
  - A search up the column for the nearest bright thing (the shader's 40 steps a pixel) becomes a belt of heat that moves: one read and one write
    a cell a field, and the steady state on a still scene is the same picture. The melt then moves by itself, and a moving scene sheds melt.
  - Cooling at one rate for all heat gave short drips with long dim ends. A rate that falls with the heat (x (heat / 16 + 2) / 16) gives the
    still's long thin red tips from the same lengths.
  - A wave along the drip cut it into dashes ("rain or sparks", the coordinator). A lump that only adds, in full to the width and a quarter to the
    temperature, keeps the drip whole; the wave's blocks in a wide curtain were the same thing.
  - Too many thin drips in the dark came from sources a few pixels large. [1 6 1] across, a pole down the lines and a smooth step instead of a
    hard threshold start a drip only under what is really bright.
  - The white level as a gain in hardware (down at once, up slowly) instead of in the processor: the processor is one field late, and a cut from
    dark to bright would have been white for about twenty fields (by the processor's easing rate; not tried).
  - A switch that only removes a grain is dead to the eye: Glass with Scene = Live got its own look (light squared, half the colour).
  - Paper sizes of the two new heavy stages were low by two times (pixel 1,161 / 805 LUT / FF, column 1,000 / 580). The plan's margin took it.

How it differs from the still on the page
  - Same picture: the same lamps melt, the comb hangs from the same places, yellow at the top and red at the tips, the dark stays dark.
    Measured on the page's frame at 720p (still / program): light 53.6 / 48.0, colour 39.1 / 42.4. The light is lower because the output stage
    puts white at 767 (x 11 / 16) where the page dims x 13 / 16; with that taken out the program is about 6 % brighter than the still.
  - A drip starts under the smoothed light of its column (24 units wide, about 16 units down), not under single bright pixels: small lights give
    shorter, cooler drips, and the comb's teeth are those of the still but not tooth for tooth of the same length.
  - Down a drip the colour runs in straight pieces of 24 units. Lumps of hotter, wider melt travel down the drips (the still has none: it is
    one moment).
  - The picture needs time: after power-up or a cut the melt is there at once and the drips grow at Flow, about 3 seconds at Init.
  - A moving scene: the still is one moment of a calm clip. Where bright things move, every column keeps what passed over it and carries it down,
    so with long Length and large Width (Curtain) the last seconds of the scene come down as patches 24 units wide, not as smooth tongues.
  - Under a few tips a lump goes on alone as a loose drop (a quarter of the columns); with long Length there are more of them.

Sizes
  1080p, 1080i and 720p give the same picture. SD shows the 4:3 middle of it (60 of the 80 columns), drips and lengths the same.
  A drip is never thinner than one pixel: 1 unit at 1080p, 1.5 at 720p, 2 at SD. So the red tips and the threads of Width near 0 % are 1.5
  times as wide at 720p and twice as wide at SD. The grain's cells are 2 x 2 units: two pixels at 1080p, one or two at 720p, one at SD.
  SD (480i, 576i, 480p, 576p): a drip's middle sits on a whole pixel (steps of 2 units, not 1), its edge is eased over one pixel, and colour has
  the plain [1 2 1] (the wide smoothing is for the 16:9 timings). At 480i / 576i the lines of a field are 4.5 / 3.75 units apart: the tops of the
  melt are as crisp as the lines allow.
  Speed: the program counts 60 or 30 fields a second. At 50 and 25 Hz everything (Flow, the own lights) runs 5 / 6 as fast, at 24 Hz 4 / 5.

Checked in simulation (the circuit itself, compiled, at real line and field timings, random data where a block RAM is read while it is written)
  - Init beside the approved still, same clip and moment, at 720p60 after 4 seconds; the six looks beside the law's pictures; every knob at
    0 / 50 / 100 % and every switch from Init; the slider at 0 / 50 / 100 % after 7 seconds; Init at 1080p, 720p, 1080i, 480i, 576i and 480p
  - power-up: the melt is there in the first field, nothing white or garish, the drips then grow. A cut between two clips, both ways: no flash; the
    old scene's drips run on down and go out
  - a drawn picture, black with bright bars at all four edges, at 720p and 480i, and at 720p with Runs = Up: drips (flames) hang from the first
    and the last column as from the middle; an all-grey picture: first and last columns within 2 % of the rest, the first line 1.6 % darker
  - Curtain on one held frame for 7 seconds beside the law's picture: the same. On the moving dance clip it is not: what the dancer and the
    camera's movement shed comes down as patches one column wide (see below)
  - Scene = Live with Rock = Rough and with Rock = Glass, and Glass alone: three different pictures
  - no torn line in the top 200 lines of three fields of a moving clip, nor in the film sheet
  - colour steps from one pixel to the next at the output: at most 35 of 1,023 at 720p and 1080p (the wide smoothing), 136 at 480i; light up to 260
  - camera noise on one held frame, 720p60, 16 fields after 3.3 seconds: mean step of the light from field to field (of 1,023) / % of the picture
    that changes by more than 16 / by more than 64:
                Init            Curtain         Embers          Flames          Icicles         Shadows
      man       2.6/2.6/0.08    2.0/1.7/0.16    3.4/3.6/0.00    3.3/3.7/0.35    3.8/3.1/0.02    5.5/4.2/0.10
      hall      2.5/2.6/0.10
    The same frame of hall with no noise at all reads 0.75 / 0.87 / 0.10: the changes over 64 are the program's own motion (lumps and drops on
    their way, mapped: they sit on the drips and under their tips), the noise adds only small ones. A plain live picture through this kind of
    output stage reads about 7 in the first number (measured on Burst). No drip comes and goes with the noise
  - no line starting with "!!" (width, latency, blanking colour, hsync parity) in any run

Not checked
  - a pixel-for-pixel comparison with a model; the 24 / 25 / 50 Hz HD timings and 576p; slow sweeps of a knob (jumps); the switches in
    combination except Glass + Live and the presets; Flow at 0 % over the 25 seconds it needs; Osc and the own scene beyond one picture each;
    1080i in motion; more than one clip for the tear test. The sheet of the knobs was made before Glass + Live was changed (the change
    touches only that pair, which has its own sheet)

Only hardware can tell
  - the hue: Lava must be yellow to red. If it comes out in greens and blues, U and V are swapped
  - thick HD HDMI bars: yellow drips beside black are edges of up to 260 of 1,023 in the light, and they move. [1 2 1] and white at 767 are in
  - whether the lumps' speed and the drips' growth read as melt running, and whether what a moving scene sheds (blocks one column wide at long
    Length and large Width) reads as melt or as a mosaic
  - the gain that finds the scene's white on a real camera (auto exposure, a lamp switched on)

Build (stock)
  8 of 8, no timing miss, seed 1 on all configs.
  config           Fmax MHz   LC     RAM
  HD Analog         83.62      6,808  20
  HD HDMI           79.43      6,817  20
  HD Dual           86.72      6,941  21
  HD Standalone     88.65      6,740  20
  SD Analog         84.01      6,954  21
  SD HDMI           87.73      6,845  23
  SD Dual           85.88      7,043  24
  SD Standalone     87.73      6,898  23
  HD Analog on other seeds: 84.96 (2), 86.72 (3).
  HD HDMI HSYNC pin skew -2.07 ns on seed 1.
  About 190 logic cells are free under the gate of 7,000 on HD Analog; block RAM has 8 left on SD Dual; the processor has 198 words left.
