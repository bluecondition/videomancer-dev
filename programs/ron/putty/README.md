# Putty

Warps. Every program in this folder bends the live picture itself: the camera is the material, and the program is what is done to it. Named after the
putty that lifts a print off a newspaper and lets you stretch it.

**State (2026-12-31): 20 of 20 built.** Concept round 38 was a page of thirty live sketches; Ron approved eighteen, marked two "maybe" (safecracker,
wobbulator) and passed on ten (chesterfield, foolscap, highwater, maelstrom, undertow, nonpareil, fondue, swell, swivel, starry). "Build the approved
and maybe" (2026-12-30) makes twenty. A folder here means the program is built; its SUMMARY.md says how, and what differs from the sketch.

## The panel they share

| Control | On every program |
|---|---|
| K1 to K5 | its own |
| K6 Camera | strength of the camera, 100 % by default. At 0 % a printed test sheet goes through the same warp |
| S7 to S10 | its own |
| S11 Source | Video, or the test sheet |
| P12 | the warp itself: almost nothing at 0 %, everything at 100 % |

## Where the bent picture comes from

The chip has 32 block RAMs and no room for a frame, so each warp is drawn from one of three stores.

| Store | What it holds | What it allows |
|---|---|---|
| line | the line before the one being drawn | moves sideways only, at full sharpness |
| ring | the last 32 or so lines of a small picture, 4-bit brightness | moves of up to about 48 HD lines up or down, nearly full sharpness |
| copy | the last picture at 128 x 128 points, 4-bit brightness, colour at 64 x 32 | reads from anywhere, one read a pixel, softer |

## The twenty

Cells (of 7,680) and block RAMs (of 32) are those of HD Analog; the speed is that of the slowest of the eight builds (74.25 MHz needed).

### Cloth, paper and rubber

| Program | The warp | Slider | Store | Built | Cells / RAM | Slowest |
|---|---|---|---|---|---|---|
| [wringer](wringer/) | The picture is wrapped round square columns and wrung like a wet towel. | Wring | line | v0.1.0 | 6,709 / 27 | 83.4 MHz |
| [streamer](streamer/) | A curtain of strips hangs from a rail. The wind twists them, and their coloured backs flash. | Twist | line | v0.1.0 | 5,991 / 28 | 85.9 MHz |
| [banner](banner/) | The picture is heavy cloth in the wind. Folds run from the pole to the free end. | Wind | ring | v0.1.0 | 5,564 / 28 | 92.3 MHz |
| [latex](latex/) | The picture is printed on a rubber sheet. Fingers take hold of it, pull, and let go. | Pull | copy | v0.1.1 | 6,879 / 28 | 86.6 MHz |

### Liquid

| Program | The warp | Slider | Store | Built | Cells / RAM | Slowest |
|---|---|---|---|---|---|---|
| [globule](globule/) | Clear blobs rise as in a lava lamp, touch and join, and bend everything behind them. | Size | copy | v0.1.0 | 6,773 / 28 | 76.3 MHz |

### Glass, mirrors and shock

| Program | The warp | Slider | Store | Built | Cells / RAM | Slowest |
|---|---|---|---|---|---|---|
| [glazier](glazier/) | Patterned glass slides past in front of the picture. Eight kinds: ribbed, hammered, pyramids, bullseye, raindrops, basket weave, wavy and cracked. | Thickness | ring | v0.1.0 | 6,911 / 28 | 77.8 MHz |
| [funhouse](funhouse/) | A row of bent mirrors. Each one pulls the picture wide in one place and narrow in another. | Bend | line | v0.1.0 | 6,318 / 26 | 84.9 MHz |
| [compound](compound/) | The eye of a fly. Each lens takes in more and more, until every one holds the whole picture. | Zoom Out | copy | v0.1.0 | 6,864 / 27 | 80.4 MHz |
| [shockwave](shockwave/) | Blasts run out through the picture and throw everything aside as they pass. | Force | copy | v0.1.0 | 6,868 / 28 | 79.5 MHz |
| [aura](aura/) | Waves run along the shapes in the picture, from light to dark, and bend it as they go. | Strength | ring | v0.1.0 | 6,598 / 27 | 88.0 MHz |

### Space and machines

| Program | The warp | Slider | Store | Built | Cells / RAM | Slowest |
|---|---|---|---|---|---|---|
| [planetoid](planetoid/) | The camera lifts off and looks down, until the picture is the whole surface of a small world. | Lift Off | copy | v0.1.1 | 6,361 / 28 | 86.9 MHz |
| [siphon](siphon/) | The picture pours out of one point and into another, copy after copy. | Pull | copy | v0.1.0 | 6,760 / 26 | 80.3 MHz |
| [wormhole](wormhole/) | A bending tunnel with walls made of the picture, and the live picture at the far end. | Plunge | copy | v0.1.1 | 6,864 / 28 | 81.0 MHz |
| [rotogravure](rotogravure/) | The picture runs over printing cylinders that lie across the screen. | Curl | copy | v0.1.0 | 3,968 / 27 | 83.1 MHz |
| [safecracker](safecracker/) | The picture is cut into dial rings. They turn to their stops, click, and now and then come home. | Scramble | copy | v0.1.1 | 6,483 / 28 | 79.0 MHz |

### Strings and scans

| Program | The warp | Slider | Store | Built | Cells / RAM | Slowest |
|---|---|---|---|---|---|---|
| [zither](zither/) | The picture is strung on strings. Whatever moves in it plucks them, and a hand strums across. | Pluck | line | v0.1.0 | 5,834 / 28 | 86.5 MHz |
| [barley](barley/) | The picture is printed on a field of stalks, and the wind goes over it. | Wind | line | v0.1.0 | 6,474 / 28 | 81.0 MHz |
| [whiplash](whiplash/) | Someone cracks the picture like a whip, and the wave runs down it line by line. | Crack | line | v0.1.1 | 3,803 / 20 | 97.7 MHz |
| [propeller](propeller/) | A camera that reads line by line while the picture swings, so every line is caught at another angle. | Swing | copy | v0.1.1 | 6,543 / 27 | 82.9 MHz |
| [wobbulator](wobbulator/) | The picture on an old tube while someone holds magnets to it. The beam's lines show how it bends. | Curl | copy | v0.1.0 | 6,868 / 28 | 75.6 MHz |

Build one: `./build_set.sh putty <name>` from the repo root → `out/rev_b/ron/putty/<name>.vmprog`.
The VHDL is generated from small Python files, see [_tools](_tools/). It is plain VHDL and builds without them.
