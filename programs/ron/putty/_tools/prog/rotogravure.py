"""ROTOGRAVURE: the picture runs over printing cylinders that lie across the screen"""
import math
from pipe import *
import make, cpu38
TITLE, VERSION = "Rotogravure", "0.1.0"
WORDS = 1024
WRAPS = ("sqv", "PH[x]")
SMALL = True
DESC = "The picture runs over printing cylinders that lie across the screen, one above the other."
CATS = ["Warp", "Material", "Pattern"]
ABOUT = """
The picture runs over one to eight printing cylinders that lie across the screen. Each one shows its strip of the picture wrapped round it: stretched
flat on the crown, crowded into the dark nip where two cylinders meet, narrower where the paper is further away, with a long shine on the steel.

Engine:
  picture   stored whole at 128 x 128 points (4 bits, sharpened, dithered; colour 64 x 32), read anywhere, straight lines in between
  cylinder  every line knows its cylinder, its angle on it (arc sine) and from these the picture line, the width, the light and the shine: all sums of the
            little processor, once a line. The pixel pipeline only counts along the line and reads
"""
KNOBS = [("Cylinders", 44, "one drum to eight thin rollers", None),
         ("Speed", 34, "how fast the paper runs", None),
         ("Perspective", 45, "how much further away the nips are than the crowns", None),
         ("Uneven Sizes", 45, "all alike to thick and thin", None),
         ("Chrome", 55, "the long shine and the dark in between", None)]
SWITCHES = [("Side", "Outside", "Hollow", "the paper runs over the cylinders, or inside hollow ones"),
            ("Direction", "All Alike", "Alternate", "every other cylinder turns the other way"),
            ("Gears", "One Speed", "Own Speeds", "each cylinder at its own speed"),
            ("Shift", "Straight", "Sideways", "neighbouring cylinders slide apart sideways")]
SLIDER = ("Curl", 66, "from a nearly flat sheet rolling by to paper wrapped halfway round every cylinder")
PRESETS = [("Init", {}),
           ("Newspaper Run", dict(k1=52, k2=58, k3=60, k4=70, k5=60, s8=1, p12=88)),
           ("Single Drum", dict(k1=0, k2=36, k3=70, k4=0, k5=80, p12=100)),
           ("Corrugated", dict(k1=100, k2=35, k3=30, k4=0, k5=50, s7=1, p12=62)),
           ("Out of Step", dict(k1=66, k2=45, k3=50, k4=85, k5=75, s9=1, s10=1, p12=92)),
           ("Rolling Flat", dict(k1=40, k2=40, k3=40, k4=30, k5=50, p12=14))]

NOTES = dict(mark="Approve",
    what="""The picture runs over one to eight printing cylinders that lie across the screen, one above the other. On the crown of each the paper is flat and near; towards the nip where two cylinders meet it is crowded, dark and further away (narrower). A long shine lies on the steel. The paper runs all the time.""",
    law=dict(K1="1 to 8 cylinders, with a dead band; both ends reach their number", K2="0.05 to 3.9 picture heights in 10 s, square law", K3="how much wider the view is in the nips than on the crowns, 0 to 1.2 with the slider",
             K4="0 = all alike, 100 % = each edge moved by up to 0.95 of a cylinder's half height", K5="the shine (a broad and a narrow band) and the darkness between the crowns",
             P12="the paper goes 14 to 87 degrees round each side of a cylinder; perspective, light and shine grow with it. Below 8 % it stays at 8 %, so the controls of the cylinders still act"),
    engine="""
  picture    128 x 128 points of 4 bits in block RAM (a point 15 x 8.4 units; a unit = a line of a 1080-line picture), sharpened and dithered when written; colour 64 x 32 points.
             Four neighbours are read at once and blended. Even and odd pixels read a quarter of a point apart, so the blend needs few levels
  processor  1,023 of 1,024 words. A field: glides, cylinder edges, centres, one division a cylinder. A line (640 clocks on average, 926 at most, of 858 at NTSC; it catches up):
             arc sine by a search in a 33-entry sine table, picture line, width, light and two shines
  pixels     one counter along the line, the store, light, shine: latency 28""",
    learned=["A processor of 2 clocks an instruction with a serial product can do an arc sine, two squares and three light sums on every line of NTSC. Each word it hands over must come before the next line starts: the picture's words first, the test sheet's last.",
             "The processor must stand still until the first field starts. Running from power-up it can write into its own program.",
             "A line that takes longer than a line is fine now and then: the next ones catch up, because the start of a line is only a flag that waits."],
    sketch=["The picture comes from a store of 128 x 128 points (sketch: 160 x 90).", "Cylinder sizes come from a fixed table (the sketch's random numbers), so they are the same every time."],
    checked="""Six presets beside the sketch's six looks; every control at 0 / 50 / 100 %; six sizes from 1080p to NTSC and PAL; the processor on the simulated chip against its emulator, word by word, in all presets at NTSC (0 differences); no overflow in any preset. Camera noise (the same moment with two different grains, 17 of 1,023 a pixel): 7.3 in the picture; averaged over 4 x 4 pixels 5.7 becomes 6.9. Long runs: 1,500 fields of the processor in the emulator, two presets; every phase that goes round does so at a whole period. Not checked: a full-size 1080p picture by eye.""",
    open=["The hues, the camera's colour with this placement, thin lines or thick bars on HD HDMI.", "Whether the picture is sharp enough: it is the softest kind of warp in the set."],
    weak=["The nips are only a few lines high with eight cylinders; the picture in them is a smear (as on real rollers)."])

def pipe(P, b):
    b.mix()
    u = P.dda("u", 8, 14, 6)
    v = P.par("v", 0, 255.99, 6)
    y, c = b.copy(u, v)
    g, gc, s = P.par("g", 0, 1.98, 14), P.par("gc", 0, 1.98, 14), P.par("s", 0, 255, 0)
    b.out(*b.shade(y, c, g, s, gc))


S = [round(32768 * math.sin(k * math.pi / 64)) for k in range(33)]
CONST = dict(S_=S[:32], L_=[round(2048 * 512 / (S[k + 1] - S[k])) for k in range(32)])
CPU = "S = S_\nL = L_\n" + make.CPU_HEAD + '''
ust = [1092, 1092, 1638, 2913, 2913, 2913, 2913]
us0 = ust[i]
''' + make.glide("k3", "k4", "k5", k=2) + "\ng12 = g12 + ((max(p12, 2600) - g12) >> 2)\n" + make.hold("k1") + '''
HT = [17280, 8640, 5760, 4320, 3456, 2880, 2469, 2160]
HR = [21000, 0 - 29000, 9000, 27000, 0 - 17000, 0 - 30000, 14000, 0]
HS = [12500, 25500, 9000, 21500, 15500, 27000, 11000, 18500]
E = [0] * 8
YC = [0] * 8
IN = [0] * 8
SC = [0] * 8
AA = [0] * 8
PH = [0] * 8
n1 = (h1 * 0.9999) >> 12
h = HT[n1]
# how far round the cylinder the paper goes: 14 to 87 degrees (16384 = 90)
q = g12 * g12
q = q * q
q = q * q
pm = g12 * 0.311 + q * 0.0915 + 2640
c1 = sin(pm)
ocp = 32767 - sin(pm + 16384)
ip = div(2048, pm)
kk = ((pm * pm) << 1) * 0.42
wr = (g12 * g3) * 0.45 + 16384
kp = g12 * (g3 * 0.52 + 3277)
gp = min(g12 * 1.5 + 3277, 32767)
g1 = gp * 0.58
ga = 16384 - (gp >> 1) + (g1 * 0.1)
gb = g1 * 0.98
kn = min(g12 * 1.4, 32767) * 0.92
kz = (g5 * 0.55) * min(g12 * 1.5, 32767)
ks = g5 * min(g12 * 2 + 6554, 32767)
# the paper: 1/256 points a field
rt = ((k2 * k2) * 0.0148 + 8) * fs * 3.2
hs = hs + (rt * 0.31)
j = 0
a = 0 - 17280
e = a
while j <= n1:
    e = e + h + h
    b = 17360
    if j < n1:
        b = e + (HR[j] * ((h * 0.95) * g4))
    rh = max((b >> 1) - (a >> 1), 60)
    E[j] = b
    YC[j] = a + rh
    z = rt
    if s9 < 0:
        z = rt * HS[j] << 1
    w = (rh * 0.474074) * wr << 1
    if s8 < 0:
        if odd < 0:
            z = 0 - z
            w = 0 - w
    PH[j] = PH[j] + z
    AA[j] = w
    ns = 0
    while rh < 8200:
        rh = rh + rh
        ns = ns + 1
    SC[j] = ns
    IN[j] = div(8192, rh)
    a = b
    odd = 0 - 1 - odd
    j = j + 1
odd = 0
bow = 0 - 17129
if s7 < 0:
    bow = 17129
y = (lp >> 3) - 17280
dy = lp >> 2
j = 0
sd = 0
start()
while True:
    if y >= E[j]:
        j = j + 1
        sd = 0 - 1 - sd
        start()
    ds = ds + dd
    m = ds * inv << 1
    xs = m * c1
    ax = abs(xs) << 1
    k = 0
    i = k + 16
    if ax >= S[i]:
        k = i
    i = k + 8
    if ax >= S[i]:
        k = i
    i = k + 4
    if ax >= S[i]:
        k = i
    i = k + 2
    if ax >= S[i]:
        k = i
    i = k + 1
    if ax >= S[i]:
        k = i
    q = ((ax - S[k]) << 4) * L[k]
    ps = (k << 9) + q
    if xs < 0:
        ps = 0 - ps
    f = ((ps + ps) * ip) << 2
    vv = bb + f * aa
    f2 = (f * f) << 1
    zz = f2 + ((f2 * (16384 - f2)) << 1) * kk
    # width of the picture here: wider views in the nips
    z = zz
    if s7 < 0:
        z = 16384 - zz
    z = kp * z << 1
    us = us0 + us0 * z
    ux = uo - z * 0.1253
    # light from above
    gl = ga + (max((16384 - (zz * ocp)) * 0.8525 + xs * bow, 0) * gb << 1)
    m = 16384 - abs(m)
    if s7 >= 0:
        if m < 1800:
            q = (((1800 - m) << 3) * 0.57) << 1
            gl = gl - ((gl * ((q * q) * kn << 1)) << 1)
    gd = gl - ((gl * (zz * kz)) << 1)
    if s7 < 0:
        xs = 0 - xs
    sp = 0
    q = 2458 - abs(xs + 9175)
    if q >= 0:
        q = (q << 3) * 0.8333
        sp = q * q << 1
    q = 4014 - abs(xs - 10158)
    if q >= 0:
        q = q << 2
        sp = (q * q) * 0.9
    sh2 = sp * ks
    gy = min(gd + sh2 * 0.56, 32400)
    sv = sh2 * 0.0092
    ''' + make.CPU_PRE + '''
    wait()
    v = vv
    u_0 = ux
    u_s = us
    g = gy
    gc = gd
    s = sv
''' + make.ind(make.CPU_OUT) + '''
    y = y + dy
def start():
    global ds, dd, inv, aa, bb, uo
    ds = y - dy - YC[j]
    dd = dy
    q = SC[j]
    while q > 0:
        ds = ds + ds
        dd = dd + dd
        q = q - 1
    inv = IN[j]
    aa = AA[j]
    bb = YC[j] * 0.237037 + 4064 + (PH[j] >> 2)
    uo = 0 - 42
    if s10 < 0:
        uo = 470 + (hs >> 2)
        if sd < 0:
            uo = 0 - 554 - (hs >> 2)
def div(a, b):
    q = 0
    i = 15
    while i > 0:
        q = q + q
        t = a + a - b
        if t >= 0:
            a = t
            q = q + 1
        else:
            a = a + a
        i = i - 1
    return q
''' + cpu38.SIN
