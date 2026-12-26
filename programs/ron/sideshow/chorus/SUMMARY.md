CHORUS LINE (programs/ron/sideshow)
v0.1.0 built 2026-12-26. Concept round 33, approved by Ron from six stills. The controls are the page's.

What it does
  Four paper dolls across the picture, cut from the live scene, on painted blue and green paper, each with a soft shadow and a pale cut edge towards the
  light. Knobs are their joints; the slider makes them dance the can-can round that pose, each .15 bars after her neighbour.

Controls
  K1 Arms         .15 .. 3.0 rad from hanging (default 50 %, level)
  K2 Elbows       -2.1 .. 2.1 rad (default 44 %)
  K3 Legs         0 .. 2.3 rad, the right leg out to the side, the left one a sixth of it (default 0 %)
  K4 Knees        0 .. 2.2 rad; the lower foot always stands on the floor (default 0 %)
  K5 Lean         -.5 .. .5 rad (default 50 %, straight)
  K6 Camera       camera strength (default 100 %). Toward 0 %: cream paper
  S7 Garland      Off / On: every second doll mirrored, x .74, the others x 1.08
  S8 Dancers      Scene / Solid: red paper (second row blue) in front of the scene
  S9 Second Row   Off / On: .64 the size, half way between the front ones, .125 bars late
  S10 Stage       Paper / Night: glowing outlines, one colour a dancer; with S8 the scene x .35 behind them
  S11 Source      Video / Osc
  P12 Dance       0 % the pose, still .. 100 % can-can (default 100 %) (headline)
  Presets: Init, As Posed, Garland (S7), Solid (S8), Two Rows (S9), Night (S10), Night Two Rows (S9, S10), Jumping Jacks (S7; K3 and K4 in use).

Engine (one latency in every mode: processing_delay_clks 20)
  Shell of the round 26 base without its map (timing, input, Osc, output with light x 11 / 16). Everything in units of a 1080-line picture.
  processor  678 of 1,024 words, once a field: knobs (glide 1/8 a field), the clock (1.3 s a bar at every field rate), 32 numbers for each of 11 dancers
  joints     in vertical blanking, 23 for each dancer: angle, sine, length, sum, scale. 40,200 clocks with the processor. Within 1 to 3 units of the shader
  painter    a line ahead: a scan of all joints finds the 18 pieces and 15 discs a dancer has on it; one 14 x 7 multiplier in 21 phases, a new piece every
             8 clocks, gives three straight distances (two long sides, the end) and their slopes; a search in 7 steps finds the first word, then 8 pixels a
             clock. A sample every second pixel: who is on top (4), how deep (6), light (2), who is below (4)
  reader     the pixel between two samples of one dancer is their mean, between two dancers the lower one's, so edges are placed to a fraction of a pixel
  shadow     who is on top once every 8 x 8 units, read again 24 units further right and down, straight between four cells; it falls only on what lies behind
  night      depth runs outside too: 64 steps, half a unit up to 8 from the outline, 1 up to 16, 2 up to 32 (half units all the way with the narrower margins). A table
             gives the mixture (64 steps, no screen), another the colour, for each dancer at 8 distances: nearly white on the line, her own further off. The line of who is
             in front is never broken (4 units outside); beyond that the nearest outline has the pixel
  colour     Cb at the even pixels, Cr at the odd ones, through one mixer and one multiplier, put together at the output with [1 2 1] of its own kind
  RAM        painter 8, processor 4, joints 3, shadow 2, root and joints' steps 2, constants 2, colours 2, sine 1, mixtures 1, sync delay 1 = 26

Line time (random poses): Night, 8 poses x 3 fields each, one row / two rows: 1080p 1,856 / 1,844 and 1080i 1,840 / 1,844 of 2,200 clocks, 720p 1,384 / 1,512 of 1,650, 480p 876,
NTSC 884, PAL 896 of 858 (864) + 138 that can be caught up. No line lost in any of these with one row, nor at HD with two. At SD with two rows 2 to 6 % of the lines of a busy pose lose
part of the back row, and in one pose of 8 some lines were not finished (PAL 33 of 864).

Learned here
  - A RAM's read register with an initial value ('0') costs a gate on every bit that comes out: yosys keeps a flip-flop "has been read" and masks with it. With 'X' the same netlist lost
    140 LUTs. Not for every RAM: five here (single write and read, no enable) then lose no_rw_check, so look at "emulate_transparency" in the log after each change.
  - Neon is mostly the core: light x 1.3 and colour toward white within 2 units, then the law's own curve. A coloured band of one tone never looks like light.
  - The dearest thing in a glow is not its width but its steps: half units near the line, coarse ones where it is flat, 64 levels in the mixture.
  - The first full version was 8,635 cells / 27 RAM. A store with one sample for every two pixels halved the lanes and the RAM and shows the same picture, because what is stored is
    a distance, and distances can be averaged. That and the freed RAM as tables brought it to 7,020 / 25; the two syncs' 17 clocks in a ring of block RAM
    instead of flip-flops (34 of them) made it 6,967 / 26.
  - A pixel between two dancers must take the lower one: the upper one's edge lies nearer to her sample than the outline's room, so it is not on her yet.
  - Chroma in turns (Cb even, Cr odd) through one path: about 180 cells, and the output's [1 2 1] over its own kind makes it a little softer, which the encoders like.
  - The output's x 11 / 16 belongs in the gain before it (68 = as it is, x 3 / 4): one adder and a clamp less. The camera's colour is cut at 240 of 256 for that, else it
    turns over.
  - What is nearer, side or end, can be settled for two samples at a time.
  - A clamped depth still has the slope added for the other samples of a word: a table must be flat a few steps before the clamp, or stripes of 8 pixels appear.
  - The line store's word past the right edge is read as the last pixel's neighbour: it has to be painted and cleared too, and the bank must not turn before.

How it differs from the stills on the page
  - Joints are not rounded into each other: necks and shoulders have small corners. A kicked skirt ends in a point where the page's is round.
  - The glow of Night ends at 32 units (page: still there at 60), 16 with a second row or at SD, 8 at SD with both. 40 units would need about 2,100 of the 2,200 clocks and one more
    bit through the painter. Where two glows meet the nearer outline has the pixel, on the page they add up: a small step in colour there.
  - Buns and heads have a slightly flat top in the glow, and joints show faint rays outside and arcs inside (a disc is drawn as three straight lines).
  - The knee never bends past 180 degrees (K4 near 100 % at full dance).
  - The brush strokes are two slow waves and a grain, regular if you look for it.
  - Light 11 / 16 instead of 13 / 16, as in every program.
  - SD shows the picture's middle: three dancers and parts of two.

Builds
  v0.1.0, 2026-12-26, second round (Night), stock LZX flow, 8 of 8, seed 2 for all (in the TOML; seed 1 gave 75.9 on HD Analog, seed 3 74.2). out/rev_b/ron/sideshow/chorus.vmprog
                    MHz    cells  RAM            MHz    cells  RAM
  HD Analog         81.8   6,986  26   SD Analog       73.5   7,131  27   (SD needs 27 MHz)
  HD HDMI           81.1   6,986  26   SD HDMI         79.4   7,035  29
  HD Dual           83.5   7,097  27   SD Dual         74.1   7,213  30
  HD Standalone     79.7   6,910  26   SD Standalone   78.2   7,050  29
  HD Analog seeds 1 to 8: 75.9 81.8 74.2 81.8 79.0 82.2 74.3 78.4. HD HDMI's HSYNC at the encoder -0.59 ns (good above about -1.1).
  The build before it (first round, seed 1): .chorus_work/chorus_before_night.vmprog; its source: rtl_v4.
  The five day stills against that build: at most .05 % of the pixels differ by more than 8 of 255, all at joints and limb ends (the dark specks on the pale edge are gone).
  Steadiness (P12 0 %, camera with noise, change of light a field, of 1,023): Night mean 1.12, over 16: 0.17 %, over 64: 0.000 %; Night Two Rows mean 1.39, over 16: 0.18 %, over 64: 0.000 %
  Checked by simulation only: six stills, every control (first round), Night and Night Two Rows in 1080p 1080i 720p NTSC PAL 480p, first and last columns and rows, line time.
  Not checked: real interlaced sources; the K1 to K5 knobs turned while she dances; the dance film again after this round.
