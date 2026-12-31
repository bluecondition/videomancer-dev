"""ship.py [name ..]: notes of finished programs (README, SUMMARY), the folder's README with its table, and the copy of the tools in programs/ron/putty/_tools.
Commit afterwards by hand:  git add programs/ron/putty && git commit -m .. -- programs/ron/putty"""
import os, re, shutil, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import make, notes
R, W = make.R, make.W
D = R + "/programs/ron/putty"
SET = [
 ("Cloth, paper and rubber", [
  ("wringer", "The picture is wrapped round square columns and wrung like a wet towel.", "Wring", "line"),
  ("streamer", "A curtain of strips hangs from a rail. The wind twists them, and their coloured backs flash.", "Twist", "line"),
  ("banner", "The picture is heavy cloth in the wind. Folds run from the pole to the free end.", "Wind", "ring"),
  ("latex", "The picture is printed on a rubber sheet. Fingers take hold of it, pull, and let go.", "Pull", "copy")]),
 ("Liquid", [
  ("globule", "Clear blobs rise as in a lava lamp, touch and join, and bend everything behind them.", "Size", "copy")]),
 ("Glass, mirrors and shock", [
  ("glazier", "Patterned glass slides past in front of the picture. Eight kinds: ribbed, hammered, pyramids, bullseye, raindrops, basket weave, wavy and cracked.", "Thickness", "ring"),
  ("funhouse", "A row of bent mirrors. Each one pulls the picture wide in one place and narrow in another.", "Bend", "line"),
  ("compound", "The eye of a fly. Each lens takes in more and more, until every one holds the whole picture.", "Zoom Out", "copy"),
  ("shockwave", "Blasts run out through the picture and throw everything aside as they pass.", "Force", "copy"),
  ("aura", "Waves run along the shapes in the picture, from light to dark, and bend it as they go.", "Strength", "ring")]),
 ("Space and machines", [
  ("planetoid", "The camera lifts off and looks down, until the picture is the whole surface of a small world.", "Lift Off", "copy"),
  ("siphon", "The picture pours out of one point and into another, copy after copy.", "Pull", "copy"),
  ("wormhole", "A bending tunnel with walls made of the picture, and the live picture at the far end.", "Plunge", "copy"),
  ("rotogravure", "The picture runs over printing cylinders that lie across the screen.", "Curl", "copy"),
  ("safecracker", "The picture is cut into dial rings. They turn to their stops, click, and now and then come home.", "Scramble", "copy")]),
 ("Strings and scans", [
  ("zither", "The picture is strung on strings. Whatever moves in it plucks them, and a hand strums across.", "Pluck", "line"),
  ("barley", "The picture is printed on a field of stalks, and the wind goes over it.", "Wind", "line"),
  ("whiplash", "Someone cracks the picture like a whip, and the wave runs down it line by line.", "Crack", "line"),
  ("propeller", "A camera that reads line by line while the picture swings, so every line is caught at another angle.", "Swing", "copy"),
  ("wobbulator", "The picture on an old tube while someone holds magnets to it. The beam's lines show how it bends.", "Curl", "copy")])]


def built(n):
    f = D + "/%s/SUMMARY.md" % n
    if not os.path.exists(f):
        return None
    t = open(f).read()
    r = re.findall(r"^  (?:HD|SD) \S+ +([\d.]+) +([\d,]+) +(\d+)$", t, re.M)
    assert len(r) == 8, n
    return re.search(r"^v(\S+) ", t, re.M).group(1), r[0][1], r[0][2], min(float(x[0]) for x in r)


def readme():
    done = {n: built(n) for _, l in SET for n, *_ in l}
    k = sum(v is not None for v in done.values())
    o = ["# Putty", "", "Warps. Every program in this folder bends the live picture itself: the camera is the material, and the program is what is done to it. Named after the",
         "putty that lifts a print off a newspaper and lets you stretch it.", "",
         "**State (%s): %d of 20 built.** Concept round 38 was a page of thirty live sketches; Ron approved eighteen, marked two \"maybe\" (safecracker," % (notes.time_(), k),
         "wobbulator) and passed on ten (chesterfield, foolscap, highwater, maelstrom, undertow, nonpareil, fondue, swell, swivel, starry). \"Build the approved",
         "and maybe\" (2026-12-30) makes twenty. A folder here means the program is built; its SUMMARY.md says how, and what differs from the sketch.", "",
         "## The panel they share", "", "| Control | On every program |", "|---|---|", "| K1 to K5 | its own |",
         "| K6 Camera | strength of the camera, 100 % by default. At 0 % a printed test sheet goes through the same warp |", "| S7 to S10 | its own |",
         "| S11 Source | Video, or the test sheet |", "| P12 | the warp itself: almost nothing at 0 %, everything at 100 % |", "",
         "## Where the bent picture comes from", "", "The chip has 32 block RAMs and no room for a frame, so each warp is drawn from one of three stores.", "",
         "| Store | What it holds | What it allows |", "|---|---|---|", "| line | the line before the one being drawn | moves sideways only, at full sharpness |",
         "| ring | the last 32 or so lines of a small picture, 4-bit brightness | moves of up to about 48 HD lines up or down, nearly full sharpness |",
         "| copy | the last picture at 128 x 128 points, 4-bit brightness, colour at 64 x 32 | reads from anywhere, one read a pixel, softer |", "",
         "## The twenty", "", "Cells (of 7,680) and block RAMs (of 32) are those of HD Analog; the speed is that of the slowest of the eight builds (74.25 MHz needed).", ""]
    for t, l in SET:
        o += ["### " + t, "", "| Program | The warp | Slider | Store | Built | Cells / RAM | Slowest |", "|---|---|---|---|---|---|---|"]
        for n, w, s, st in l:
            b = done[n]
            o.append("| %s | %s | %s | %s | %s |" % ("[%s](%s/)" % (n, n) if b else "`%s`" % n, w, s, st, "v%s | %s / %s | %.1f MHz" % b if b else "not yet | | "))
        o.append("")
    o += ["Build one: `./build_set.sh putty <name>` from the repo root → `out/rev_b/ron/putty/<name>.vmprog`.",
          "The VHDL is generated from small Python files, see [_tools](_tools/). It is plain VHDL and builds without them.", ""]
    open(D + "/README.md", "w").write("\n".join(o))
    print("README: %d of 20 built" % k)


TOOLS = "pipe.py cpu38.py base38.py polar.py make.py notes.py ship.py emu.py cosim.py cosim.cpp p38.py pack.sh hs.sh where.py peek.py sk.py crit.sh num.py words.py cfg.sh same.py elem.py probe.py edges.py".split()


def tools():
    os.makedirs(D + "/_tools/prog", exist_ok=True)
    for f in TOOLS:
        shutil.copy2(W + "/tools/" + f, D + "/_tools/" + f)
    for f in os.listdir(D):
        if os.path.exists(D + "/%s/SUMMARY.md" % f) and os.path.exists(W + "/prog/%s.py" % f):
            shutil.copy2(W + "/prog/%s.py" % f, D + "/_tools/prog/%s.py" % f)
    open(D + "/_tools/README.md", "w").write("""# How the putty programs are made

Copies of the working files in `.putty_work/` (not in git). Each program's `.vhd` and `.toml` are generated from one Python file, `prog/<name>.py`.

| File | What it does |
|---|---|
| `pipe.py` | compiler for the pixel path: expressions with known ranges in, VHDL with the registers placed by a linear program out |
| `cpu38.py` | the small processor of every program (512 to 1,024 words of 16 bits, 18-bit accumulator, 2 clocks an instruction): compiler for a small Python-like language, and an emulator |
| `base38.py` | what all programs share: input, sync, picture store, test sheet, output |
| `polar.py` | logarithms and angles per pixel |
| `elem.py` | several things that act on the whole picture (blasts, fingers): one of them a pixel, straight lines from block to block; a square root |
| `make.py` | `prog/<name>.py` to `programs/ron/putty/<name>/<name>.vhd` and `.toml` |
| `emu.py`, `cosim.py`, `cosim.cpp` | the processor alone: clocks and overflows; the VHDL processor against the emulator, word by word, with the room each word has before it is needed |
| `peek.py` | one field on the emulator, then the values of named variables and ports |
| `num.py` | the compiled pixel path worked out in numbers, whole pictures at once: a 1080p picture in 15 seconds, every control or every format on one sheet in a minute |
| `same.py` | one picture from the exact simulation of the chip and from the numbers, pixel by pixel (0 differences is normal; with the stored copy 1 to 2 pixels in 1,000 differ, on the lines where it is being written) |
| `probe.py` | single registers of the simulated chip against the numbers, along one line: finds where a difference begins |
| `edges.py` | the outer pixel columns and the top and bottom lines of the simulated chip's pictures against their neighbours (the output's smoothing also uses the pixels just outside the picture; numbers worked out by turns are not all there on the first lines) |
| `p38.py`, `sk.py` | pictures of a program in the fast simulator, beside its sketch; the six sketch stills on one sheet |
| `pack.sh`, `where.py`, `crit.sh`, `hs.sh` | cells of HD Analog; the same signal by signal; the slowest path, hop by hop; HD HDMI pin reading |
| `words.py`, `cfg.sh` | the processor's words, source line by source line; one configuration built the stock way |
| `notes.py`, `ship.py` | README and SUMMARY, this copy |

They expect to live in `.putty_work/tools` and `.putty_work/prog` at the repo root.

The tools grew while the programs were built, so a program's `.vhd` is what the tools of its day made of its source. Making an old one again with
these files can give different (not worse) VHDL: check and build it like a new one. The `.vhd` in the program's folder is the one that was built.
""")


if __name__ == "__main__":
    for n in sys.argv[1:]:
        notes.main(n)
    tools()
    readme()
