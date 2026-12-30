"""sk.py <name>: the six stills of a sketch on one sheet -> view/sk_<name>.jpg"""
import json, sys
from PIL import Image, ImageDraw, ImageFont
W = "/home/ron/videomancer-dev/.putty_work"
for n in sys.argv[1:]:
    L = json.load(open(W + "/still/looks.json"))[n]
    S = Image.new("RGB", (3 * 860, 2 * 510), (20, 20, 24)); d = ImageDraw.Draw(S); f = ImageFont.load_default(20)
    for i, l in enumerate(L[:6]):
        p = Image.open(W + "/still/%s_%d.jpg" % (n, i)).convert("RGB").resize((854, 480), Image.LANCZOS)
        x, y = i % 3 * 860, i // 3 * 510
        S.paste(p, (x, y + 26)); d.text((x + 4, y + 2), "%s (%s)  %s" % (l["n"], l["c"], {k: v for k, v in l.items() if k in ("k", "s", "p")}), fill=(235, 235, 235), font=f)
    S.save(W + "/view/sk_%s.jpg" % n, quality=90); print(W + "/view/sk_%s.jpg" % n)
