"""notes.py <name>: README.md and SUMMARY.md of a putty program from its program file (prog/<name>.py, NOTES = {..}), the log of the stock build (logs/<name>.log)
and the pin reading (logs/<name>.hs).   NOTES: mark ("Approve" / "Maybe"), what, law {control: text}, engine, learned [..], formats, sketch [..], checked, open [..], weak [..]"""
import os, re, sys, textwrap, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import make
R, W = make.R, make.W
STORE = {"copy": "The bent picture is drawn from a small stored copy (128 x 128 points), so it is softer than the camera and one frame old at most.",
         "line": "Every line is drawn from the line before it, read at any place: at the camera's full sharpness and only a line late. The picture moves sideways only.",
         "ring": "The picture is drawn from its own last 32 rows (480 x 360 points a picture), about twice as fine as a small stored copy: any distance sideways, about 40 units (of 1,080) up or down. It stands 45 units lower than the camera's; the top edge is spread out to fill that gap."}
CF = ["HD Analog", "SD Analog", "HD HDMI", "SD HDMI", "HD Dual", "SD Dual", "HD Standalone", "SD Standalone"]


def time_():
    import datetime
    return datetime.date.today().isoformat()


def fill(t, i=2, w=150):
    out = []
    for p in t.strip("\n").split("\n"):
        out += textwrap.wrap(p.strip(), w - i) or [""]
    return "\n".join(" " * i + l if l else "" for l in out)


def bullets(l, w=150):
    return "\n".join("\n".join(textwrap.wrap(t, w - 4, initial_indent="  - ", subsequent_indent="    ")) for t in l)


def main(name):
    m = make.load(name)
    N = m.NOTES
    toml = open(R + "/programs/ron/putty/%s/%s.toml" % (name, name)).read()
    lat = int(re.search(r"processing_delay_clks = (\d+)", toml).group(1))
    log = re.sub(r"\x1b\[[0-9;]*m", "", open(W + "/logs/%s.log" % name, errors="replace").read())
    F = re.findall(r"Fmax: ([\d.]+) MHz, LCs: (\d+)/7680.*?RAMs: (\d+)/32", log)
    assert len(F) == 8, len(F)
    assert all(float(f[0]) >= 74.25 for f in F), F
    hs = open(W + "/logs/%s.hs" % name).read()
    h = re.search(r"HDMI hs-clk ([+-][\d.]+) data ([+-][\d.]+)\.\.([+-][\d.]+)", hs)
    about = [p.replace("\n", " ") for p in m.ABOUT.strip("\n").split("\n\n")]
    cap = lambda t: t[0].upper() + t[1:]
    pc = lambda k: "0-100%" if len(k) < 4 or not k[3] else "%d steps: %s" % (len(k[3]), ", ".join(k[3]))
    r = ["# " + m.TITLE, "", about[0], "", "**P12 (%s):** %s." % (m.SLIDER[0], m.SLIDER[2]), "", "## Controls", "", "| | Control | Range | What it does |", "|---|---|---|---|"]
    for i, k in enumerate(m.KNOBS):
        r.append("| K%d | %s | %s | %s |" % (i + 1, k[0], pc(k), cap(k[2])))
    r.append("| K6 | Camera | 0-100% | Strength of the camera. At 0% a printed test sheet goes through the same warp |")
    for i, k in enumerate(m.SWITCHES):
        r.append("| S%d | %s | %s / %s | %s |" % (i + 7, k[0], k[1], k[2], cap(k[3])))
    r += ["| S11 | Source | Video / Osc | The camera, or the test sheet alone |", "| P12 | %s | 0-100%% | See above |" % m.SLIDER[0], "", "## Presets", "", ", ".join(p[0] for p in m.PRESETS) + ".", "", "## Technical notes", "",
          "- Program type: processing; core `yuv444_30b`.", "- Input-to-output latency: %d clocks (`processing_delay_clks`)." % lat]
    r += ["- " + t for t in N.get("tech", [(lambda b: STORE["line" if b.lined else "ring" if b.ringed else "copy"])(make.pipes(m)[1])])]
    r += ["- The same picture at 1080p, 1080i, 720p and SD.", "- Built and timed at the full 74.25 MHz HD pixel clock.", "", "## License", "", "GPL-3.0-only. Copyright (C) 2026 czartroniks.", ""]
    open(R + "/programs/ron/putty/%s/README.md" % name, "w").write("\n".join(r))
    s = ["%s (programs/ron/putty)" % m.TITLE.upper(), "v%s built %s. Concept round 38 (thirty warps). Ron marked it %s on 2026-12-30 and wrote \"Build the approved and maybe\"." % (m.VERSION, N.get("date") or time.strftime("%Y-%m-%d", time.localtime(os.path.getmtime(W + "/logs/%s.log" % name))), N["mark"]),
         "The idea, the controls and the six looks are the page's sketch (made by the builder, seen and marked by Ron). How they are done here, and everything under", "\"Differs from the sketch\", are the builder's own decisions.", "",
         *([fill(N["history"])[2:].replace("\n  ", "\n"), ""] if N.get("history") else []), "What it does", fill(N["what"]), "", "Controls"]
    rows = [("K%d %s" % (i + 1, k[0]), k[2], k[1]) for i, k in enumerate(m.KNOBS)] + [("K6 Camera", "the camera over the printed test sheet, in 16 steps", 100)] + [("S%d %s" % (i + 7, k[0]), "%s / %s: %s" % (k[1], k[2], k[3]), None) for i, k in enumerate(m.SWITCHES)]
    rows += [("S11 Source", "Video / Osc (the test sheet)", None), ("P12 " + m.SLIDER[0], m.SLIDER[2], m.SLIDER[1])]
    for a, t, d in rows:
        t = N.get("law", {}).get(a.split()[0], t)
        if d is not None:
            t += " (default %s)" % ("%d %%" % d if a[0] == "P" or a == "K6 Camera" or not (len(m.KNOBS[int(a[1]) - 1]) > 3 and m.KNOBS[int(a[1]) - 1][3]) else m.KNOBS[int(a[1]) - 1][3][d])
        s.append("\n".join(textwrap.wrap(t, 128, initial_indent="  %-20s" % a, subsequent_indent=" " * 22)))
    s += ["  Presets: " + ", ".join(p[0] for p in m.PRESETS), "", "Engine (one latency in every mode: processing_delay_clks %d)" % lat, N["engine"].strip("\n"), "", "Learned here", bullets(N["learned"]), "", "Sizes and speed (stock build, %s, 8 of 8 configs)" % ("seed %d" % m.SEED if getattr(m, "SEED", None) else "default seed"),
          "                 MHz    cells   block RAM"]
    s += ["  %-13s %6.2f    %s   %s" % (c, float(f[0]), "{:,}".format(int(f[1])), f[2]) for c, f in zip(CF, F)]
    if h:
        a, b, c = map(float, h.groups())
        w = lambda v: "%.2f ns %s" % (abs(v), "after" if v > 0 else "before")
        s.append("  HD HDMI pin reading: HSYNC %s the clock, data %s to %s it (one reading, no sweep)." % (w(a), w(b), w(c)))
    if N.get("seed"):
        s += [fill(N["seed"])]
    s += ["", "Timings", fill(N.get("formats", "The same picture at all of them; every size is a share of the picture's height.")), "", "Differs from the sketch", bullets(N["sketch"]), "", "Checked in simulation", fill(N["checked"]), "What only the hardware can show", bullets(N.get("open", []) or ["the hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI"])]
    if N.get("weak"):
        s += ["Weak", bullets(N["weak"])]
    open(R + "/programs/ron/putty/%s/SUMMARY.md" % name, "w").write("\n".join(s) + "\n")
    print(name, "README.md SUMMARY.md written; slowest %.2f MHz" % min(float(f[0]) for f in F))


if __name__ == "__main__":
    for n in sys.argv[1:]:
        main(n)
