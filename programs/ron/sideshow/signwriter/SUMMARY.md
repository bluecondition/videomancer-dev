SIGNWRITER (programs/ron/sideshow)
v0.1.0 built 2026-12-26. Concept round 33, approved by Ron from six stills. The controls are the spec's.

What it does
  Your own word of up to five signs as a neon sign in a shop window; the live scene is the street behind it. Every letter is a glass tube along
  its outline, or a face of lit plastic (S8). The sign lights the scene, the scene goes dark and blue as the sign comes on, and with S10 the
  lower part of the screen is a wet street with scene and sign upside down in it. The slider is the current.

Controls
  K1 .. K5        First .. Fifth Sign: 32 places of 32 counts each, 1..26 = A..Z, 27 !, 28 ?, 29 &, 30 heart, 31 star, 32 blank (default VIDEO).
                  A held knob follows once it is 4 counts away, so noise can't flip a sign and both ends are within reach
  K6 Camera       camera strength (default 100 %). Toward 0 % a dark grey wall takes the camera's place
  S7 Colours      One: red word, blue frame / Each Letter: pink, amber, green, blue, violet, warm white frame
  S8 Letters      Tubes / Lit Faces
  S9 Chase        Off / On: 2.4 steps a second; one letter more each step, then all for three steps
  S10 Street      Dry: signs 560 units high, middle at 512 / Wet: 440 high, middle at 366, mirror below 770 (default)
  S11 Source      Video / Osc
  P12 Current     0 % off .. 42-60 % steady .. 100 % too much (default 55 %) (headline). Below 42 % each letter and the frame catches by itself, 1.6
                  looks a second, with embers; above 60 % up to 2.5 times the light: the white core grows to the whole tube, the glow gets paler and
                  wider, the room's light rises to a pink flood (warm white with S7 on Each Letter); a small hum, and one letter at a time blows
                  and catches again, every 5 to 1.7 s
  Presets: Init (VIDEO, wet), Open, Love, Hot l (30 %), Disco (lit faces), Too Much (*ART*, 100 %), Bar (chase), Diner.

Engine (one latency in every mode: processing_delay_clks 56)
  Shell of the round 26 base (timing, input, Osc, camera level, processor, output with [1 2 1] on Y, U and V, white at 767). Lengths in units of a
  1080-line picture.
  signs      31 fields of 16 x 24 cells of 4 bits, drawn for this program as polygons and arcs (heavy, narrow capitals) and fitted: the half-way line of the
             quadratic B-spline lies on the outline (0.5 units rms, 2.1 at worst) and the slope across it is even
  reader     one walk along the word; six signs in a ring; three cells of a column a fetch; field and both slopes a pixel; distance = field / slope
             (slope from max + 3/8 min, reciprocal from a table). The mirror uses the same reader, rows running backwards 1.75 times as fast
  frame      distance from a rectangle with round corners: square and root by table
  light      a table by distance for the letters and one for the frame: white core, coloured edge and glow, and a softer line for the wet street
  bloom      columns of 32 units, Y Cb Cr, spread by the processor from the letters' currents, one node a line in the background, x one number a
             line for the height
  mirror     the scene above the street in 60 x 16 cells of light and 30 x 16 of colour, kept and shown in the same field, so nothing can tear
  processor  1,278 of 1,280 words (full), four clocks an instruction. A line's work takes 512 to 850 clocks; at SD it is never more than 2 clocks behind
  too much   where the sum of all light passes six times white the colour is dropped (not in the water): that makes the core white and wide
  water      two waves, 118 and 47 units long, 2.5 and 3.7 s a turn, against each other, the short one half as high; up to 0.8 of a pixel at the
             seam and 5 at the bottom of a 1080-line picture
  RAM        signs 12, processor 5, mirror 4, ring 2, bloom and tube numbers, two light tables, roots 1 each = 27

Build
  HD Analog 6,987 cells, 27 RAM; SD Dual 7,214 cells, 31 RAM. 8 of 8 configs, no seed line in the TOML, stock flow. SD Standalone passed on seed 2:
  its seed 1 ran into the 300 s limit and the stock flow moved on (385 s in all); the other seven passed on seed 1.
  HD Analog 81.5 MHz, HD HDMI 84.6, HD Dual 87.1, HD Standalone 86.0; the SD configs 87.8 to 92.6.
  HD HDMI, seed 1: HSYNC pin against the clock -0.25 ns, data -2.7 to -0.9 ns.

Measured in the simulator
  Still scene with camera noise, 720p, current 55 %: mean change of the light a field 0.9 of 1023, none by more than 16. At 100 %: 2.9 mean, 0.13 %
  of the pixels by more than 16, none over 64.
  From 60 to 100 %, 4 s each: one letter at a time goes out and comes back, about once a second at 100 %; in a twentieth of a second at most 7 % of the
  picture changes by a tenth of full scale (20 % once, with Chase on), so no large part flashes.
  First field after power-up is already right; the slider glides up from 0, so the sign switches itself on in about 8 fields.
  Hard cut between two clips: scene, its light and the wet street are the new clip's in the very first field.
  A sign knob turned slowly over three signs: each changes once, cleanly, the others stay.
  One picture each at 576p, 720p50, 1080p25 and 1080p24, all as at 720p60. All 31 signs read at 720p and at 480i; the & is the least clear.

How it differs from the stills
  - The letters are my own drawing: strokes of even width and open counters, where the page's font had tubes touching inside D, O, V and A. The heart is
    shorter.
  - The glow close to the letters is a little wider and brighter than in the stills. At 100 % the frame's own glow is bluer and narrower than in the
    still, the scene a little more magenta, and the tubes have a thin edge of full colour around the white.
  - Lit faces are stronger in colour and have a black edge; the still's are paler with a faint one.
  - The wet street sways in two slow waves, more with depth, and has no fine vertical streaks (tried: they looked like noise). It has no dark first
    lines at the seam.
  - Three ties on a tube that runs down, two on one that runs across, at fixed places in the letter instead of every 112 units.
  - The black ends are plain black, the chains are plain dark links, both without the thin highlight.
  - Which letter is out at a given moment is chance.

Video sizes
  1080p, 1080i and 720p show the same picture. SD shows the 4:3 middle (1440 of 1920 units); there words of four and five signs are drawn narrower (295
  and 236 units a letter instead of 375 and 300), so the frame stays inside the picture. The scene behind is the same scale. At 480i and 576i ties
  and cable are one line thick.

What only hardware can tell
  - Whether the bright thin tubes draw bars on HD HDMI (smoothing on Y, U and V and white at 767 are built in).
  - Whether red on the camera scene keeps its colour (U / V order as in the other round 26 programs).
  - How the first line of the wet street and the hum above 60 % look on a real screen.

Learned here
  - Inside a round-cornered frame the corner distance never gets past the corner radius: a glow that has not reached zero by then tints the whole inside.
  - The processor's words from 1,024 on are read only: an instruction that is written over must stay below (the assembler now refuses it).
  - A colour difference above half the scale wraps at the output when the shoulder's maximum is clamped: clamp the colour there too. It showed as green
    specks on red tubes at full current.
  - A white core is not more white light but less colour: with luma and chroma clamped each by itself, a bright red burns out to orange or yellow.
  - A brightness in 32 steps down the picture is fine in the dark and shows as bands once the street is flooded: a small number that changes from line
    to line, added before the rounding, takes them away.
  - A square f x f puts the same pair of bits on both inputs of an adder: feed the second factor from an inverted copy.
  - Colours seen through 1 - exp(-k c) a channel are not the shader's colours: for tables of light and colour difference take the hue after that curve.
