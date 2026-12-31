# SUGARCOAT v2.2 — control cards

Defaults (captured on hardware 2026-12-05): Candy Shop, Sprinkles 0, Scale 25%, Shade 100%, Level −10%,
Gloss 59%, Lines On, Split Adaptive, Bank A, Angle Straight, **Map Luma**, Variety 5.

| Control | Name | Range | What it does |
|---|---|---|---|
| K1 | Theme | Candy Shop / Bakery / Chocolate / Frosting / Liquorice / Pastel / Gummy / Peppermint | Which candies are in the case: 8 for the brightness levels (dark to light) and 24 for the hues (8 hues, each dark, middle and light). |
| K2 | Sprinkles | 0..100% | Scatters sprinkles over everything. 0 = none (a few candies are always sprinkled). Turning up adds sprinkles, makes them longer and thicker (24 x 6 to 44 x 12 units) and from 2% up lays a second layer between the first; 100% covers about a quarter of the candy. |
| K3 | Scale | 0..100% | Continuous zoom of every candy, x1 at 0% to x16 at 100%, about the middle of the screen; glides. |
| K4 | Shade | 0..100% | How much of the picture's light and dark the candy keeps. 0 = every candy in its own colours. A candy is never darkened past the point where its pattern shows (its mean brightness stays about 60 codes above black). |
| K5 | Level | −100..100% | Shifts the picture's brightness before it is sorted: left gives more of the dark candies, right more of the light ones. Centre = unchanged. |
| K6 | Gloss | 0..100% | Strength of the shading, the highlights and the embossed edges. 0 = flat cut paper; highlights appear from about 15%. |
| S7 | Lines | Off / On | Thin black line where the candy changes (2 px x 1 line at 1080p). Off = just the mattes. |
| S8 | Split | Fixed / Adaptive | Fixed: equal brightness steps. Adaptive: each level covers about the same area of the picture; one large flat tone (a dark backdrop) takes about one level, not all of them. |
| S9 | Bank | A / B | A second helping of each theme: same idea, different candies. |
| S10 | Angle | Straight / Bias | Bias turns every candy 45 degrees. |
| S11 | Map | Chroma / Luma | Chroma: coloured regions get a candy of their own hue (a dark, a middle or a light one by the region's brightness), grey regions one by brightness. Luma (default): brightness only, so every level shows and the picture's light and dark are kept. |
| P12 | Variety | 2..8 | How many candies are on screen: 2 to 8 brightness levels, and 2 / 4 / 8 hue groups in the Chroma map. At 8 the whole case is out: up to 32 candies. |

## Themes (dark level → light level, then for each hue violet, pink, red, orange / yellow, yellow-green, green, teal, blue a dark, a middle and a light candy)

`python3 model.py --themes out.png` draws all sixteen; the lists are at the end of `tables.py`.

| Theme | Bank A | Bank B |
|---|---|---|
| Candy Shop | chocolate bar, liquorice twists, chocolate lentils, candy corn, allsorts, candy canes, gumballs, jelly beans | milk chocolate, red twists, peanut butter cups, sour belts, starlight mints, lollipops, bullseyes, candy buttons |
| Bakery | double chocolate cookie, sandwich cookies, gingerbread, chocolate chip cookie, stroopwafel, waffle cone, iced sugar cookies, meringue | rocky road, chocolate peaks, marble fudge, lattice pie, wafer layers, shortbread, Battenberg, crinkle cookie |
| Chocolate | dark bar, truffles, milk bar, chocolate frosting, peanut butter cups, nonpareils, caramel drizzle, white bar | dark bar, fingers, rocky road, peaks, double chocolate cookie, lentils, marble fudge, cookies and cream |
| Frosting | chocolate rosettes, chocolate frosting, doughnut glaze, piped buttercream, shell border, funfetti, quilted fondant, meringue | chocolate rosettes, caramel drizzle, strawberry buttercream, rosettes, mint frosting, basketweave, sugar pearls, funfetti |
| Liquorice | capsules, liquorice twists, red twists, sandwich cookies, allsorts, Neapolitan, crinkle cookie, cookies and cream | the dark case: dark bar, capsules, truffles, twists, rocky road, double chocolate cookie, nonpareils, allsorts |
| Pastel | blackberry icing, strawberry buttercream, blue raspberry rings, mint chip, bullseyes, marshmallows, rock candy, quilted fondant | raspberry twists, nonpareils, blueberry gumdrops, cinnamon hearts, lavender rosettes, cotton candy, fondant stripes, nougat |
| Gummy | red twists, chocolate lentils, blueberry gumdrops, violet rock candy, orange slices, spearmint, Turkish delight, meringue | grape twists, chocolate lentils, cherry drops, aqua rock candy, gumballs, lemon drops, conversation hearts, nougat |
| Peppermint | dark bar, red twists, gingerbread, candy canes, starlight mints, spearmint, peppermint bark, quilted fondant | liquorice twists, chocolate peaks, gingerbread, cinnamon hearts, candy canes, ribbon candy, peppermint bark, sugar pearls |

Notes
- K1 and P12 have 8 counts of hysteresis at every zone edge; a control resting at full scale
  still selects its last zone, and K1 at rest at the bottom its first.
- Candy Shop is the captured default look; the other presets are hand-written starting points
  (all Map Luma since v2.1.0). Capture real ones with `./capture_preset.sh` (program_id
  `com.czartroniks.sugarcoat`).
- v1.2.2's controls (Clean, Contrast, Outline, Shade switch, Sprinkles switch, Strength) are
  gone or moved: cleaning is built into the mattes, Shade and Sprinkles are knobs, Lines replaces
  Outline, Variety replaces Strength. K1 Theme, K3 Scale, K5 Level, K6 Gloss, S9 Bank and S11
  Map are where they were.
