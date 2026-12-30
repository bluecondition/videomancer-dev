# Putty

Warps. Every program in this folder bends the live picture itself: the camera is the material, and the program is what is done to it. Named after the
putty that lifts a print off a newspaper and lets you stretch it.

**State (2026-12-30): thirty concepts, nothing built.** Twenty of them are to be chosen (concept round 38, a page of live sketches). A concept gets its
folder here, `putty/<name>/`, when it is approved.

## The panel they share

| Control | On every program |
|---|---|
| K1 to K5 | its own |
| K6 Camera | strength of the camera, 100 % by default. At 0 % a printed test sheet goes through the same warp |
| S7 to S10 | its own |
| S11 Source | Video, or the test sheet |
| P12 | the warp itself: almost nothing at 0 %, everything at 100 % |

## Where the bent picture comes from

The chip has 32 block RAMs and no room for a frame, so each warp is drawn from one of three stores. The sketches keep to them too.

| Store | What it holds | What it allows |
|---|---|---|
| line | the line being drawn | moves sideways only, at full sharpness |
| ring | the last 34 or so lines of a 480 x 360 picture, 4-bit brightness | moves of up to about 48 HD lines up or down, nearly full sharpness |
| copy | the last picture at 160 x 90, 4-bit brightness, colour at 64 x 36 | reads from anywhere, one read a pixel, softer |

## The thirty

Fit is a guess made from the sketch. Nothing has been sized.

### Cloth, paper and rubber

| Concept | The warp | Slider | Store | Fit |
|---|---|---|---|---|
| `wringer` | The picture is wrapped round square columns and wrung like a wet towel. | Wring | line | likely |
| `streamer` | A curtain of strips hangs from a rail. The wind twists them, and their coloured backs flash. | Twist | line | likely |
| `foolscap` | Sheets of paper with the picture on them roll up from their edges, and roll back. | Roll up | line | likely |
| `banner` | The picture is heavy cloth in the wind. Folds run from the pole to the free end. | Wind | ring | tight |
| `chesterfield` | The picture becomes a padded sofa, puffed up between deep buttons. The cushions breathe. | Stuffing | ring | likely |
| `latex` | The picture is printed on a rubber sheet. Fingers take hold of it, pull, and let go. | Pull | copy + live | tight |

### Liquid

| Concept | The warp | Slider | Store | Fit |
|---|---|---|---|---|
| `highwater` | The picture floods. Above the line it is dry; below, it lies on the water upside down, or sinks. | Water level | copy + live | tight |
| `maelstrom` | The picture goes down the drain in a spiral, with light on the ridges and foam on top. | Pull | copy | tight |
| `undertow` | Slow currents carry the picture about in big folds, with lines of equal depth drawn on top. | Strength | copy | tight |
| `nonpareil` | Marbled paper. The picture is flat inks floating on water, and combs are drawn through it. | Combed | copy | likely |
| `fondue` | Thick drips run down over the picture and carry its colours along. | Heat | copy + live | tight |
| `globule` | Clear blobs rise as in a lava lamp, touch and join, and bend everything behind them. | Size | copy + live | hard |

### Glass, mirrors and shock

| Concept | The warp | Slider | Store | Fit |
|---|---|---|---|---|
| `glazier` | Patterned glass slides past in front of the picture. Eight kinds: ribbed, hammered, pyramids, bullseye, raindrops, basket weave, wavy and cracked. | Thickness | ring | tight |
| `funhouse` | A row of bent mirrors. Each one pulls the picture wide in one place and narrow in another. | Bend | line | likely |
| `compound` | The eye of a fly. Each lens takes in more and more, until every one holds the whole picture. | Zoom out | copy | likely |
| `shockwave` | Blasts run out through the picture and throw everything aside as they pass. | Force | copy + live | tight |
| `aura` | Waves run along the shapes in the picture, from light to dark, and bend it as they go. | Strength | ring | tight |
| `swell` | The picture in rows of flat dots, blown up from behind by moving balls, like an op-art print. | Swell | copy | tight |

### Space and machines

| Concept | The warp | Slider | Store | Fit |
|---|---|---|---|---|
| `planetoid` | The camera lifts off and looks down, until the picture is the whole surface of a small world. | Lift off | copy | hard |
| `siphon` | The picture pours out of one point and into another, copy after copy. | Pull | copy | tight |
| `wormhole` | A bending tunnel with walls made of the picture, and the live picture at the far end. | Plunge | copy + live | hard |
| `rotogravure` | The picture runs over printing cylinders that lie across the screen. | Curl | copy | likely |
| `safecracker` | The picture is cut into dial rings. They turn to their stops, click, and now and then come home. | Scramble | copy | tight |
| `swivel` | Squares hinged at their corners turn against each other. The sheet opens and shows what is behind it. | Open | copy | tight |

### Strings, strokes and scans

| Concept | The warp | Slider | Store | Fit |
|---|---|---|---|---|
| `zither` | The picture is strung on strings. Whatever moves in it plucks them, and a hand strums across. | Pluck | line | tight |
| `barley` | The picture is printed on a field of stalks, and the wind goes over it. | Wind | line | tight |
| `starry` | The picture is stirred into a field of eddies and painted along them in thick strokes. | Stir | copy | hard |
| `whiplash` | Someone cracks the picture like a whip, and the wave runs down it line by line. | Crack | line | likely |
| `propeller` | A camera that reads line by line while the picture swings, so every line is caught at another angle. | Swing | copy | likely |
| `wobbulator` | The picture on an old tube while someone holds magnets to it. The beam's lines show how it bends. | Curl into a ring | copy | tight |

Build one, once it exists: `./build_set.sh putty <name>` → `out/rev_b/ron/putty/<name>.vmprog`
