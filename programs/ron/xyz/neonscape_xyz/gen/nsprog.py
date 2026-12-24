#!/usr/bin/env python3
"""Neonscape XYZ: the drawn art, the per-field microprogram and the run table.  Run it to write ../land_pkg.vhd.

Units: the beam's square is 8192 x 8192, y down; x is kept 4096 higher (0 .. 16383), so what lies off the screen keeps
its slope.  Art is in px of the 1080-line picture of Neonscape: 1 px = 194 / 32 units, 1350 x 1080 px fill the picture.
Lengths on the floor are cells, 8 fraction bits.  A cell z cells away is c = F / z units wide and lies E c below the
horizon.  Angles are 1024 to a turn (4 fraction bits where they are added up).
"""
import math, os, sys
sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
from landasm import *

MESH = False
F, E, PX = 5000, 691, 194                       # lens, eye height (2.7 cells), units x 32 to a px
TOP, BOT = 819, 7373                            # the picture, 5 : 4
FAR = 52                                        # cells: where the lanes end
RT, RM, RC = 6318, 7276, 7132                   # the road seen from the side: its far edge, the dashes in front of the car, the car's wheels
NN, NF, NC = 14, 24, 13                         # knots of the near and the far range, blocks of the city
NSTAR, NSLIT, NPALM, NDROP = 20, 22, 43, 26
MAXPASS = 5

# ---- vertices
VHOR = 0
VNEAR = VHOR + 2                                # 8 rows and the ridge
VNCOL = VNEAR + 9 * NN
VFAR = VNCOL + 2 * NN                           # 4 rows, the ridge, the columns; or the city: outlines, then lines
VFCOL = VFAR + 5 * NF
VLANE = VFAR + 14 * NC
VROW = VLANE + 58                               # 16 rows a cell apart, 8 four cells apart
VDASH = VROW + 4 * 24
VPALM = VDASH + 18
VCAR = VPALM + 4 * NPALM
VDISC = VCAR + 76
VSLIT = VDISC + 33
VCLOUD = VSLIT + 2 * NSLIT
VBIRD = VCLOUD + 60
VSTAR = VBIRD + 30
VEND = VSTAR + 2 * NDROP                        # or the rain
VGAIN = 992
assert VEND <= VGAIN, VEND

# ---- objects: bits of the scene's mask = gain groups
HOR, NEAR, FARR, CITY, LANES, ROWS, ROAD, PALM, CAR, DISC, SLIT, CLOUD, BIRD, STAR, RAIN = range(15)


def bits(*g): return sum(1 << b for b in g)


FL = bits(HOR, LANES, ROWS)
TUN = 2048
LANDS = [FL, FL | bits(FARR), FL | bits(FARR, NEAR), FL | bits(CITY), FL | bits(CITY, NEAR), FL | bits(NEAR, PALM, ROAD, CAR),
         FL | bits(CITY, PALM, ROAD, CAR), bits(LANES, ROWS, ROAD, CAR) | TUN]
SKIES = [bits(*g) >> 9 for g in ((DISC, SLIT), (DISC, SLIT, CLOUD), (DISC, SLIT, BIRD), (DISC, SLIT, STAR, CLOUD, BIRD), (DISC, STAR),
                                 (DISC, STAR, CLOUD), (DISC, CLOUD, RAIN), (STAR, BIRD))]

# ---- art, px, y up
NEARH = [300, 390, 290, 200, 100, 44, 24, 60, 180, 370, 250, 310, 140, 60, 230, 400]           # knot 6 is the middle
FARH = [120, 90, 160, 130, 210, 150, 90, 130, 70, 190, 60, 30, 170, 80, 120, 200, 150, 100, 180, 90, 60, 130, 220, 160, 90, 140, 180, 110, 60, 150, 200, 140]
#        a block of the city, 128 px: a tower's height and width, the kind of each of its four lines (0 a floor, 1 a bay)
BLOCKS = [(210, 78, 0), (150, 60, 15), (300, 64, 5), (110, 92, 0), (190, 70, 10), (260, 84, 0), (120, 66, 15), (170, 88, 6),
          (330, 62, 0), (270, 80, 15), (130, 72, 5), (230, 66, 0), (100, 90, 15), (250, 74, 10), (180, 60, 0), (290, 82, 5)]
RANK = [0, 682, 341, 682, 0, 682, 341, 682]                                                   # which rows of a mesh come first


def frond(a, l, dr, w):
    """a leaf: out along one edge, back along the other one, starting off the middle"""
    ca, sa = math.cos(a), math.sin(a)
    def at(t, o):                               # t along the leaf, o across it
        x, y = ca * l * t, sa * l * t - dr * t * t; dx, dy = ca * l, sa * l - 2 * dr * t; n = math.hypot(dx, dy)
        o *= w * math.sin(math.pi * min(1, .12 + t * .92))
        return x - dy / n * o, y + dx / n * o
    return [at(t, 1) for t in (.09, .4, .72)] + [at(1, 0)] + [at(t, -.9) for t in (.72, .4, .09)]


def palm():
    p = [(5, 0), (8, 90), (16, 180), (23, 252)]
    for a, l, dr, w in ((.22, 152, 128, 10), (.88, 148, 72, 10), (1.62, 122, 8, 10), (2.32, 148, 74, 10), (2.95, 154, 126, 10)):
        p += [(19 + x, 268 + y) for x, y in frond(a, l, dr, w)]
    return p + [(14, 252), (3, 180), (-5, 90), (-9, 0)]


CLOUDP = [(-140, 0), (-150, 16), (-118, 30), (-96, 28), (-78, 54), (-30, 64), (0, 86), (48, 80), (66, 56), (100, 58), (120, 34), (146, 30), (142, 0), (-140, 0), None]
M = None                                        # the stroke ends
REAR = [(4, 52), (200, 52), (206, 96), (196, 112), (142, 122), (104, 172), (88, 180), (4, 180), (4, 168), (94, 168), (126, 124), (4, 124), (4, 112), (196, 112),
        (206, 86), (4, 86), (4, 80), (40, 80), (40, 62), (4, 62), M, (186, 82), (186, 64), (84, 64), (84, 82), (186, 82), M,
        (190, 52), (190, 18), (130, 18), (130, 52), M,
        (4, 198), (214, 198), (214, 166), (203, 190), (168, 190), (173, 116)]               # half a car; the other half is its mirror image
SIDE = [(-246, 34), (-250, 62), (-240, 86), (-116, 98), (-60, 134), (44, 138), (122, 96), (242, 68), (250, 48), (246, 34), (-246, 34), M,
        (-108, 98), (-56, 128), (42, 131), (110, 98), (-108, 98), M, (-6, 130), (-6, 98), M,
        (-254, 134), (-184, 127), (-182, 119), (-232, 119), (-236, 112), (-252, 112), (-254, 134), M, (-216, 119), (-207, 88), M,
        (-250, 68), (-228, 66), (-228, 52), M, (100, 96), (97, 40),
        (97, 40), (-30, 40), (-28, 96), M, (236, 68), (236, 52), (250, 50)]                 # the second line is a run of its own
WHEELS = [-144, 142]
BIRDP = [(-26, 20), (-12, 34), (0, 0), (12, 34), (26, 20), None]                            # x, how far the point beats
CLOUDS = [(-470, 330, 1.0), (150, 404, .8), (540, 345, .95), (-160, 452, .72)]
BIRDS = [(-250, 372, 0), (-196, 402, 300), (-128, 384, 650), (-70, 424, 150), (-170, 446, 800)]
PALMS = [(-560, 1.0, 1), (-330, .92, -1), (330, .96, 1), (560, 1.04, -1)]
STARS = [(-624, 474), (-548, 402), (-470, 497), (-398, 445), (-322, 502), (-236, 482), (-150, 506), (-52, 490), (40, 508), (128, 478), (214, 503), (300, 470),
         (372, 507), (446, 428), (508, 490), (590, 446), (622, 330), (-612, 300), (-334, 356), (352, 344)]


def art():
    """-> words, first word of each table; the third field of the words carries tables of its own"""
    xy = []; at = {}; fl = []; af = {}
    def put(name, pts): at[name] = len(xy); xy.extend((0, -512) if p is None else (int(round(p[0])), int(round(p[1]))) for p in pts)
    def flag(name, v): af[name] = len(fl); fl.extend(int(round(q)) for q in v)
    put('palm', palm()); assert len(palm()) == NPALM
    put('cloud', CLOUDP); put('bird', BIRDP); put('rear', REAR); put('side', SIDE); put('stars', [(x // 2, y) for x, y in STARS[:NSTAR]])
    put('clouds', [(x // 2, y) for x, y, _ in CLOUDS]); put('birds', [(x // 2, y) for x, y, _ in BIRDS]); put('palms', [(x // 2, s * m * PX) for x, s, m in PALMS])
    flag('nearh', [h / 2 for h in NEARH]); flag('farh', [h / 2 for h in FARH]); flag('cityh', [h / 2 for h, _, _ in BLOCKS]); flag('block', [w | p << 7 for _, w, p in BLOCKS])
    flag('land', LANDS); flag('sky', SKIES); flag('rank', RANK); flag('cscale', [s * PX for _, _, s in CLOUDS]); flag('bphase', [p for _, _, p in BIRDS])
    assert len(fl) <= len(xy); fl += [0] * (len(xy) - len(fl))
    return [art_word(x, y, f) for (x, y), f in zip(xy, fl)], at, af


def runs():
    r = [run_word(VHOR, 0, 1, HOR, light=1, wr=3, wre=1), run_word(VNEAR + 8 * NN, 0, NN - 1, NEAR, light=1, wr=1, wre=1)]
    r += [run_word(VNEAR + i * NN + (NN - 1 if i & 1 else 0), i & 1, NN - 1, NEAR, light=1) for i in range(8)]
    r.append(run_word(VNCOL, 0, 2 * NN - 1, NEAR, alt=1, light=1))
    r.append(run_word(VFAR + 4 * NF, 0, NF - 1, FARR, light=1, rd=1, wr=2, wre=1))
    r += [run_word(VFAR + i * NF + (NF - 1 if i & 1 else 0), i & 1, NF - 1, FARR, light=1, rd=1) for i in range(4)]
    r.append(run_word(VFCOL, 0, 2 * NF - 1, FARR, alt=1, light=1, rd=1))
    r += [run_word(VFAR + 39 * i, 0, 39 if i == 0 else 38, CITY, light=1, rd=1, wr=2, wre=1) for i in range(2)]
    r += [run_word(VFAR + 6 * NC + 52 * i, 0, 51, CITY, alt=1, light=1, rd=1) for i in range(2)]
    r.append(run_word(VDISC, 0, 32, DISC, light=1, rd=2))
    r.append(run_word(VSLIT, 0, 2 * NSLIT - 1, SLIT, alt=1, light=1, rd=2))
    r.append(run_word(VCLOUD, 0, 59, CLOUD, light=1, rd=2))
    r.append(run_word(VBIRD, 0, 29, BIRD, light=1, rd=2))
    r.append(run_word(VSTAR, 0, 2 * NSTAR - 1, STAR, alt=1, light=1, rd=2))
    r.append(run_word(VSTAR, 0, 2 * NDROP - 1, RAIN, alt=1, light=1))
    r.append(run_word(VLANE, 0, 57, LANES, alt=1, light=1))
    r += [run_word(VROW + 48 * i, 0, 47, ROWS, alt=1, light=1) for i in range(2)]
    r.append(run_word(VDASH, 0, 17, ROAD, alt=1, light=1))
    r += [run_word(VPALM + NPALM * i, 0, NPALM - 1, PALM, light=1) for i in range(4)]
    r += [run_word(VCAR + 38 * i, 0, 37, CAR) for i in range(2)]
    return r


def build():
    words, at, af = art()
    A = Asm(10, words); k = A.k
    a = lambda n: k(A.a0 + at[n]); f = lambda n: k(A.a0 + af[n])
    U = lambda px: px * PX // 32
    for n, v in (('g3', 512 << 4), ('g5', 410 << 4), ('gp', 600 << 4), ('fl', 0x34000), ('P', 0), ('cl', 0), ('tm', 0), ('rn', 0)): A.reg(n, v)
    def on(bit, l): A.andr('t', 'mk', k(1 << bit)); A.jz('t', l)                 # the scene has it, or go to l
    def px(d, s, c=k(PX)): A.mulf(d, s, c, 5)

    A.label('top')
    for n in ('k1', 'k2', 'k3', 'k4', 'k5', 'k6', 'p12', 'sw', 'tick'): A.ctl(n, n)
    for g, c in (('g3', 'k3'), ('g5', 'k5'), ('gp', 'p12')):
        A.shl('t', c, 4); A.sub('t', 't', g); A.shr('t', 't', 3); A.add(g, g, 't')
    A.andr('pan', 'sw', k(4)); A.add('tm', 'tm', 'tick')                         # tm: 2^14 a second

    # ---- travel: 15 cells a second at both ends of K4, square law, still in the middle.  Drive: fl, cells, 16 fraction bits.
    # Sideways: P, px, 10 fraction bits; the palms go with it, the near range at half, the far one at a quarter of its pace
    A.sub('v', 'k4', k(512)); A.neg('a', 'v'); A.mx('a', 'a', 'v'); A.sub('a', 'a', k(10)); A.mx('a', 'a', k(0))
    A.mulf('t', 'a', 'a', 7); A.mulf('t', 't', 'tick', 5); A.jge('v', k(0), 'fwd'); A.neg('t', 't')
    A.label('fwd'); A.mulf('u', 'tick', k(6)); A.add('cl', 'cl', 'u'); A.jnz('pan', 'pn1')
    A.add('fl', 'fl', 't'); A.mov('P', k(0)); A.jmp('pn2')
    A.label('pn1'); A.sub('cl', 'cl', 't'); A.add('P', 'P', 't')
    A.label('pn2'); A.shr('fc', 'fl', 8)                                         # cells, 8 fraction bits

    # ---- the scene: a bit an object.  mm: what is drawn mirrored too (ceiling, lake)
    for n, c, t in (('mk', 'k1', 'land'), ('t', 'k2', 'sky')):                   # a label knob may hold the label's number itself
        l = A.newl(); A.mov('u', c); A.jlt('u', k(8), l); A.shr('u', 'u', 7); A.label(l); A.ldm(n, 'u', 'af', f(t))
    A.andr('tun', 'mk', k(TUN)); A.sub('mk', 'mk', 'tun'); A.jz('tun', 'sc1'); A.andr('t', 't', k(3))
    A.label('sc1'); A.shl('t', 't', 9); A.add('mk', 'mk', 't')
    A.mov('mm', k(bits(LANES, ROWS))); A.mov('gv', k(8)); A.jnz('tun', 'sc2')
    A.mov('mm', k(0)); A.andr('t', 'sw', k(8)); A.jz('t', 'sc2')
    A.andr('mm', 'mk', k(bits(NEAR, FARR, CITY, PALM, DISC, SLIT, CLOUD, BIRD, STAR))); A.andr('mk', 'mk', k((1 << 15) - 1 - bits(LANES, ROWS))); A.mov('gv', k(5))
    A.label('sc2'); A.mov('t', k(0)); A.jz('mm', 'sc3'); A.mov('t', k(1)); A.label('sc3'); A.out('flags', 't')
    A.out('va', k(VGAIN)); A.mov('gm', 'mk'); A.mov('w', k(8)); A.call('gains'); A.mov('gm', 'mm'); A.mov('w', 'gv'); A.call('gains')
    A.andr('gap', 'mk', k(1 << ROAD)); A.jz('pan', 'sc4'); A.mov('gap', k(0))    # the floor leaves the road free
    # which height layers there are: 1 the near range, 2 far range or city, 3 the horizon alone; +4: layer 1 hides layer 2
    A.label('sc4'); A.mov('t', k(0)); A.jnz('tun', 'ly3'); A.mov('t', k(3)); A.andr('u', 'sw', k(2)); A.jnz('u', 'ly3')
    A.andr('u', 'mk', k(1 << NEAR)); A.jz('u', 'ly1'); A.mov('t', k(5))
    A.label('ly1'); A.andr('u', 'mk', k(bits(FARR, CITY))); A.jz('u', 'ly3'); A.andr('t', 't', k(4)); A.add('t', 't', k(2))
    A.label('ly3'); A.out('layers', 't')

    # ---- the camera's range; a picture without any (black, or none) leaves the lines alone.  LG: the lift, 236 px at the most
    A.ctl('ch', 'camh'); A.ctl('t2', 'caml'); A.sub('ch', 'ch', 't2')
    A.sub('t', 'ch', k(8)); A.shl('t', 't', 4); A.mn('t', 't', k(256)); A.mx('t', 't', k(0)); A.mulf('ke', 't', 'k6', 8)
    A.mx('dd', 'ch', k(33)); A.mov('dn', k(1020)); A.call('div'); A.shl('t', 'dn', 8); A.add('t', 't', 't2'); A.out('crange', 't')
    A.mulf('t', 'ke', k(41), 10); A.out('light', 't'); A.shr('LG', 'ke', 3)
    A.shr('t', 'tm', 3); A.out('sheen', 't'); A.shr('t', 'g5', 4); A.mulf('t', 't', k(190), 10)                                  # the shade between the bands of light
    A.andr('u', 'sw', k(8)); A.shl('u', 'u', 5); A.add('t', 't', 'u'); A.out('shade', 't')

    # ---- the horizon: 25 .. 75 % up the picture; a tunnel's moves a quarter as far.  zb: how far away the floor's near edge is
    A.shr('t', 'gp', 3); A.mulf('t', 't', k(1638), 10); A.sub('yh', k(5735), 't'); A.jz('tun', 'hz1')
    A.sub('t', 'yh', k(4096)); A.shr('t', 't', 2); A.add('yh', 't', k(4096))
    A.label('hz1'); A.sub('sb', k(BOT), 'yh'); A.jz('tun', 'hz2'); A.sub('t', 'yh', k(TOP)); A.mx('sb', 'sb', 't')
    A.label('hz2'); A.add('t', 'yh', 'yh'); A.out('axis', 't'); A.mov('dn', k(F * E)); A.mov('dd', 'sb'); A.call('div'); A.mov('zb', 'dn')
    A.out('va', k(VHOR)); A.lev(k(20)); A.pt(k(4096), 'yh'); A.ptx(k(12287))
    A.mov('ce', k(F * 4 // FAR)); A.mov('se', k(F * E // FAR // 256)); A.jz('tun', 'fi1'); A.add('zz', 'zb', k(4096)); A.call('fy', 'rr'); A.mov('ce', 'c'); A.mov('se', 's')

    # ---- Fill: the sun first, then the far range or the city, then the near one; and the floor's odd lines
    A.label('fi1'); A.shr('t', 'g3', 4); A.shr('u', 't', 1); A.add('t', 't', 'u'); A.mn('fs', 't', k(1023))
    for d, o in (('fm', 100), ('fn', 200)): A.sub('u', 't', k(o)); A.mx('u', 'u', k(0)); A.mn(d, 'u', k(1023))
    A.shr('lo', 't', 4); A.mn('lo', 'lo', k(31))

    # ---- the near range: knots 128 px apart, rows that flow uphill
    A.mov('ma', k(15)); A.mov('sa', k(0)); A.mov('dx', k(U(128)))
    on(NEAR, 'fa0')
    A.shr('t', 'P', 11); A.andr('u', 't', k(127)); px('u', 'u'); A.sub('x0', k(8192 - U(768)), 'u'); A.shr('i0', 't', 7)
    A.mov('ht', f('nearh')); A.mov('n', k(NN)); A.call('lift', 'rr')
    A.shr('ft', 'tm', 7); A.mov('nr', k(8)); A.mov('qs', k(48)); A.mov('ff', 'fn'); A.mov('lr', k(31)); A.out('va', k(VNEAR)); A.call('mesh', 'rr')

    # ---- the city, blocks of 128 px: a tower with four lines in it, and a lower house beside it
    A.label('fa0'); A.mov('sa', k(16)); A.shr('t', 'P', 12)
    A.andr('u', 'mk', k(1 << CITY)); A.jz('u', 'fr0')
    A.andr('u', 't', k(127)); px('u', 'u'); A.sub('x0', k(8192 - U(704)), 'u'); A.shr('i0', 't', 7)
    A.mov('ht', f('cityh')); A.mov('n', k(NC)); A.call('lift', 'rr')
    A.mov('x', 'x0'); A.mov('i', k(0)); A.mov('vo', k(VFAR)); A.mov('vl', k(VFAR + 6 * NC))
    A.label('ci1'); A.add('t', 'i0', 'i'); A.andr('t', 't', k(15)); A.ldm('h', 't', 'st', k(16)); A.ldm('w', 't', 'af', f('block'))
    A.shr('kd', 'w', 7); A.andr('w', 'w', k(127)); A.mulf('t', 'h', k(12)); A.sub('y', 'yh', 't'); px('t', 'w'); A.add('x2', 'x', 't')
    A.out('va', 'vo'); A.lev(k(0)); A.pt('x', 'yh'); A.lev(k(29)); A.pty('y'); A.ptx('x2'); A.mulf('t', 'h', k(7)); A.sub('t', 'yh', 't'); A.pty('t'); A.add('t', 'x', 'dx'); A.ptx('t'); A.lev(k(0)); A.pty('yh')   # neighbours share a wall: two strokes that fade in opposite directions
    A.mulf('sy', 'h', k(77), 5); A.mulf('sx', 'w', k(39), 5)                     # fifths
    A.out('va', 'vl'); A.mov('yl', 'yh'); A.mov('xl', 'x'); A.mov('lf', 'fm'); A.mov('j', k(4))
    A.label('ci4'); A.shr('lv', 'lf', 3); A.mn('lv', 'lv', k(15)); A.mx('lv', 'lv', k(0)); A.lev('lv'); A.sub('lf', 'lf', k(170)); A.sub('yl', 'yl', 'sy'); A.add('xl', 'xl', 'sx')
    A.andr('t', 'kd', k(1)); A.shr('kd', 'kd', 1); A.jnz('t', 'ci6'); A.pt('x', 'yl'); A.ptx('x2'); A.jmp('ci7')
    A.label('ci6'); A.pt('xl', 'yh'); A.pty('y')
    A.label('ci7'); A.djnz('j', 'ci4')
    A.add('vo', 'vo', k(6)); A.add('vl', 'vl', k(8)); A.add('x', 'x', 'dx'); A.add('i', 'i', k(1)); A.jlt('i', k(NC), 'ci1')

    # ---- or the far range: 64 px, rows that flow downhill
    A.label('fr0'); A.andr('u', 'mk', k(1 << FARR)); A.jz('u', 'di0')
    A.andr('u', 't', k(63)); px('u', 'u'); A.sub('x0', k(8192 - U(704)), 'u'); A.shr('i0', 't', 6)
    A.mov('ma', k(31)); A.mov('ht', f('farh')); A.mov('n', k(NF)); A.mov('dx', k(U(64))); A.call('lift', 'rr')
    A.shr('t', 'tm', 7); A.neg('ft', 't'); A.mov('nr', k(4)); A.mov('qs', k(96)); A.mov('ff', 'fm'); A.mov('lr', k(27)); A.out('va', k(VFAR)); A.call('mesh', 'rr')

    # ---- sun or moon; at the end of a tunnel it is as wide as the last row is deep
    A.label('di0'); on(DISC, 'cl0')
    A.andr('sun', 'mk', k(1 << SLIT)); A.mov('R', k(U(256))); A.mov('xc', k(8192)); A.sub('yc', 'yh', k(U(144))); A.jnz('sun', 'di1')
    A.mov('R', k(U(128))); A.mov('xc', k(8192 + U(330))); A.sub('yc', 'yh', k(U(330)))
    A.label('di1'); A.jz('tun', 'di2'); A.shr('t', 'se', 3); A.sub('R', 'se', 't'); A.mov('xc', k(8192)); A.mov('yc', 'yh')
    A.label('di2'); A.out('va', k(VDISC)); A.lev(k(31)); A.jz('sun', 'mo1')
    A.mov('a', k(-4096)); A.mov('da', k(512)); A.mov('n', k(33)); A.call('arc', 'rr')
    A.out('va', k(VSLIT)); A.mx('dd', 'fs', k(24)); A.mov('dn', k(400000)); A.call('div')
    A.shr('t', 'tm', 7); A.andr('t', 't', k(255)); A.shr('u', 'dn', 4); A.mulf('t', 't', 'u', 4); A.sub('a', k(4096), 't'); A.mov('j', k(NSLIT))
    A.label('sl1'); A.mov('lv', k(0)); A.jge(k(-4096), 'a', 'sl2'); A.jlt('fs', k(24), 'sl2'); A.sub('t', 'a', k(4096)); A.shr('t', 't', 9); A.add('lv', 't', k(28))
    A.label('sl2'); A.lev('lv'); A.call('polar'); A.sub('t', 'xc', 'w'); A.pt('t', 'y'); A.add('t', 'xc', 'w'); A.ptx('t'); A.sub('a', 'a', 'dn'); A.djnz('j', 'sl1'); A.jmp('cl0')
    A.label('mo1'); A.mov('a', k(4028)); A.mov('da', k(635)); A.mov('n', k(19)); A.call('arc', 'rr')      # a circle, bitten by another one
    A.mulf('t', 'R', k(31), 6); A.add('xc', 'xc', 't'); A.mulf('t', 'R', k(21), 6); A.sub('yc', 'yc', 't'); A.mulf('R', 'R', k(13), 4)
    A.mov('a', k(13831)); A.mov('da', k(-629)); A.mov('n', k(14)); A.call('arc', 'rr')

    # ---- clouds
    A.label('cl0'); on(CLOUD, 'bi0')
    A.out('va', k(VCLOUD)); A.mov('i', k(0))
    A.label('cl1'); A.mov('tb', a('clouds')); A.mov('u', 'cl'); A.call('world'); A.ldm('sx', 'i', 'af', f('cscale')); A.mov('sy', 'sx'); A.mov('p', a('cloud')); A.mov('n', k(len(CLOUDP))); A.mov('lv', k(23)); A.call('shape', 'rr')
    A.add('i', 'i', k(1)); A.jlt('i', k(4), 'cl1')

    # ---- birds
    A.label('bi0'); on(BIRD, 'st0')
    A.out('va', k(VBIRD)); A.mov('i', k(0)); A.mov('lv', k(28)); A.mov('sx', k(PX))
    A.label('bi1'); A.mov('tb', a('birds')); A.shl('u', 'cl', 1); A.call('world'); A.ldm('sy', 'i', 'af', f('bphase')); A.shr('t', 'tm', 4); A.add('t', 't', 'sy'); A.sin('t', 't'); A.shr('sy', 't', 5)
    A.mov('p', a('bird')); A.mov('n', k(len(BIRDP))); A.call('shape', 'rr'); A.add('i', 'i', k(1)); A.jlt('i', k(5), 'bi1')

    # ---- stars, spread over the sky's height, or rain, over everything
    A.label('st0'); A.mov('i', k(0)); on(STAR, 'ra0')
    A.sub('sc', 'yh', k(TOP)); A.shr('sc', 'sc', 4); A.out('va', k(VSTAR)); A.shr('sa', 'tm', 5)
    A.label('st1'); A.ldm('x', 'i', 'ax', a('stars')); A.ldm('t', 'i', 'ay', a('stars')); A.mulf('t', 't', 'sc', 5); A.sub('y', 'yh', 't')
    px('x', 'x', k(2 * PX)); A.add('x', 'x', k(8192 - 12)); A.sin('t', 'sa'); A.shr('t', 't', 8); A.add('t', 't', k(17)); A.lev('t'); A.pt('x', 'y'); A.add('x', 'x', k(24)); A.ptx('x')
    A.add('sa', 'sa', k(293)); A.add('i', 'i', k(1)); A.jlt('i', k(NSTAR), 'st1')
    A.label('ra0'); on(RAIN, 'fl0')
    A.shr('t', 'tick', 1); A.add('rn', 'rn', 't'); A.out('va', k(VSTAR)); A.mov('sa', 'rn'); A.lev(k(15)); A.mov('p', k(0)); A.mov('q', k(1400))
    A.label('ra1'); A.andr('y', 'sa', k(8191)); A.shr('t', 'y', 2); A.andr('x', 'p', k(8191)); A.add('p', 'p', 'q'); A.add('q', 'q', k(2741)); A.sub('x', 'x', 't'); A.add('x', 'x', k(5120))
    A.pt('x', 'y'); A.sub('x', 'x', k(108)); A.add('y', 'y', k(430)); A.pt('x', 'y')
    A.add('sa', 'sa', k(3037)); A.add('i', 'i', k(1)); A.jlt('i', k(NDROP), 'ra1')

    # ---- the floor's rows: 16 a cell apart, then every fourth one.  A row keeps its place in the store while it flies
    A.label('fl0'); A.mov('sl', 'sb'); A.andr('t', 'mk', k(1 << ROAD)); A.jz('t', 'fl1'); A.jz('pan', 'fl1'); A.sub('sl', k(RT), 'yh')      # the floor ends at the road seen from the side
    A.label('fl1'); on(ROWS, 'da0')
    A.add('t', 'zb', 'fc'); A.shr('i', 't', 8); A.add('i', 'i', k(1)); A.shl('z', 'i', 8); A.sub('z', 'z', 'fc'); A.mov('q', k(16))
    A.label('ro1'); A.sub('zr', 'z', 'zb'); A.shr('t', 'zr', 8); A.sub('lv', k(31), 't'); A.sub('t', k(4096), 'zr'); A.shr('t', 't', 4); A.mn('lv', 'lv', 't')
    A.andr('t', 'i', k(1)); A.jz('t', 'ro2'); A.mn('lv', 'lv', 'lo')
    A.label('ro2'); A.andr('t', 'i', k(15)); A.shl('t', 't', 2); A.add('t', 't', k(VROW)); A.call('row', 'rq'); A.add('z', 'z', k(256)); A.add('i', 'i', k(1)); A.djnz('q', 'ro1')
    A.add('t', 'fc', k(5 * 1024)); A.shr('i', 't', 10); A.shl('z', 'i', 10); A.sub('z', 'z', 'fc'); A.mov('q', k(8))
    A.label('ro3'); A.mov('lv', k(0)); A.jnz('tun', 'ro4'); A.sub('t', 'z', 'zb'); A.sub('t', 't', k(14 * 256)); A.shr('t', 't', 5); A.sub('u', k(FAR * 256), 'z'); A.shr('u', 'u', 10); A.mn('t', 't', 'u'); A.mx('lv', 'lv', 't')
    A.label('ro4'); A.andr('t', 'i', k(7)); A.shl('t', 't', 2); A.add('t', 't', k(VROW + 64)); A.call('row', 'rq'); A.add('z', 'z', k(1024)); A.add('i', 'i', k(1)); A.djnz('q', 'ro3')

    # ---- the lanes: from the floor's near edge to its far end; c, ce: a cell in quarter units
    A.shr('t', 'sl', 2); A.mulf('c', 't', k(1517), 8); A.shr('t', 'P', 10); A.andr('t', 't', k(127)); A.add('o', 't', k(14 * 128))       # how far to the left the first lane is
    A.shr('u', 'c', 4); A.mulf('t', 'u', 'o', 3); A.sub('xn', k(32768), 't'); A.mulf('t', 'ce', 'o', 7); A.sub('xf', k(32768), 't')
    A.add('yn', 'yh', 'sl'); A.add('yf', 'yh', 'se'); A.out('va', k(VLANE)); A.mov('j', k(-14))
    A.label('la2'); A.neg('u', 'j'); A.mx('u', 'u', 'j'); A.sub('lv', k(28), 'u'); A.mov('lf', k(5)); A.andr('t', 'j', k(1)); A.jz('t', 'la3'); A.mn('lv', 'lv', 'lo'); A.mn('lf', 'lf', 'lo')
    A.label('la3'); A.jz('gap', 'la5'); A.sub('t', 'u', k(2)); A.jnz('t', 'la4'); A.mov('lv', k(31)); A.mov('lf', k(9))
    A.label('la4'); A.jge('t', k(0), 'la5'); A.mov('lv', k(0))
    A.label('la5'); A.lev('lv'); A.shr('x', 'xn', 2); A.pt('x', 'yn'); A.lev('lf'); A.shr('x', 'xf', 2); A.pt('x', 'yf')
    A.add('xn', 'xn', 'c'); A.add('xf', 'xf', 'ce'); A.add('j', 'j', k(1)); A.jlt('j', k(15), 'la2')

    # ---- the road's dashes, 2 cells apart, down to the car's roof; or, from the side, 256 px apart, and its far edge
    A.label('da0'); on(ROAD, 'pa0')
    A.out('va', k(VDASH)); A.jnz('pan', 'dp0')
    A.sub('t', 'sb', k(U(240))); A.mx('dd', 't', k(200)); A.mov('dn', k(F * E)); A.call('div'); A.mov('zc', 'dn')
    A.add('t', 'zb', 'fc'); A.shr('t', 't', 9); A.shl('z', 't', 9); A.sub('z', 'z', 'fc'); A.mov('i', k(9))
    A.label('da1'); A.mx('zz', 'z', 'zc'); A.call('fy', 'rr'); A.mov('y2', 'y'); A.add('t', 'z', k(230)); A.mov('lv', k(0)); A.jge('zc', 't', 'da2'); A.shr('u', 'z', 8); A.sub('lv', k(29), 'u')
    A.label('da2'); A.mx('zz', 't', 'zc'); A.call('fy', 'rr'); A.lev('lv'); A.pt(k(8192), 'y2'); A.pty('y'); A.add('z', 'z', k(512)); A.djnz('i', 'da1'); A.jmp('pa0')
    A.label('dp0'); A.shr('t', 'P', 1); A.add('t', 't', 'P'); A.shr('ro', 't', 10); A.andr('u', 'ro', k(255)); px('u', 'u'); A.sub('x', k(8192 - U(640)), 'u'); A.mov('i', k(7)); A.lev(k(24))
    A.label('dp1'); A.pt('x', k(RM)); A.add('t', 'x', k(U(112))); A.ptx('t'); A.add('x', 'x', k(U(256))); A.djnz('i', 'dp1')
    A.lev(k(28)); A.pt(k(4096), k(RT)); A.ptx(k(12287)); A.end(); A.end()

    # ---- the palms: they stand on the horizon and sway
    A.label('pa0'); A.mov('lv', k(31)); on(PALM, 'ca0')
    A.out('va', k(VPALM)); A.mov('i', k(0)); A.shr('sa', 'tm', 6); A.lev(k(31))
    A.label('pa1'); A.mov('tb', a('palms')); A.shl('t', 'P', 3); A.neg('u', 't'); A.call('world'); A.neg('sy', 'y'); A.mx('sy', 'sy', 'y'); A.mov('sx', 'y')
    A.add('sa', 'sa', k(211)); A.sin('sc', 'sa'); A.shr('sc', 'sc', 1); A.mov('p', a('palm')); A.mov('n', k(NPALM))
    A.label('pa2'); A.ldm('t', 'p', 'ax'); px('t', 't', 'sx'); A.add('x', 'X', 't'); A.ldm('y', 'p', 'ay'); A.mulf('t', 'y', 'y', 9); A.mulf('t', 't', 'sc', 11); A.add('x', 'x', 't')
    px('t', 'y', 'sy'); A.sub('y', 'yh', 't'); A.pt('x', 'y'); A.add('p', 'p', k(1)); A.djnz('n', 'pa2'); A.add('i', 'i', k(1)); A.jlt('i', k(4), 'pa1')

    # ---- the car: from behind, one half and its mirror image; or from the side, with wheels that turn
    A.label('ca0'); on(CAR, 'end')
    A.out('va', k(VCAR)); A.shr('t', 'tm', 3); A.sin('t', 't'); A.shr('bo', 't', 8); A.mov('X', k(8192)); A.mov('sy', k(PX)); A.jnz('pan', 'cs0')
    A.add('Y', 'bo', k(BOT - U(26))); A.mov('sx', k(-PX)); A.mov('i', k(2))
    A.label('cr1'); A.mov('p', a('rear')); A.mov('n', k(len(REAR))); A.call('shape', 'rr'); A.mov('sx', k(PX)); A.djnz('i', 'cr1'); A.jmp('end')
    A.label('cs0'); A.add('Y', 'bo', k(RC)); A.mov('sx', k(PX)); A.mov('p', a('side')); A.mov('n', k(len(SIDE))); A.call('shape', 'rr'); A.end(); A.lev('lv')
    A.mov('R', k(U(34))); A.mov('yc', k(RC - U(34))); A.shl('u', 'ro', 6); A.neg('a', 'u'); A.mov('da', k(2048)); A.mov('n', k(9)); A.mov('xc', k(8192 + U(WHEELS[0]))); A.call('arc', 'rr'); A.end(); A.lev('lv')
    A.mov('n', k(9)); A.mov('xc', k(8192 + U(WHEELS[1]))); A.call('arc', 'rr'); A.mov('n', k(76 - len(SIDE) - 20)); A.label('cs1'); A.end(); A.djnz('n', 'cs1')

    A.label('end'); A.wait(); A.jmp('top')

    # ==== dn = dn / dd (dn below 2^23), a bit a turn; the quotient follows the numerator out of the same register
    A.label('div'); A.mov('rem', k(0)); A.mov('dc', k(23)); A.shl('dn', 'dn', 1)
    A.label('dv1'); A.add('rem', 'rem', 'rem'); A.jge('dn', k(0), 'dv2'); A.add('rem', 'rem', k(1))
    A.label('dv2'); A.shl('dn', 'dn', 1); A.jlt('rem', 'dd', 'dv3'); A.sub('rem', 'rem', 'dd'); A.add('dn', 'dn', k(1))
    A.label('dv3'); A.djnz('dc', 'dv1'); A.jr('rd')

    # ==== the floor at depth zz: a cell is c / 4 units wide, s = E c units below the horizon, at y
    A.label('fy'); A.mov('dn', k(F * 1024)); A.mov('dd', 'zz'); A.call('div'); A.mov('c', 'dn')
    A.shr('t', 'c', 6); A.mulf('s', 't', k(E), 4); A.andr('t', 'c', k(63)); A.mulf('t', 't', k(E), 10); A.add('s', 's', 't'); A.add('y', 'yh', 's'); A.jr('rr')

    # ==== a row of the floor at depth z, written at t: two halves left and right of the road, or one line; row i starts where row i - 1 ended
    A.label('row'); A.out('va', 't'); A.mov('zz', 'z'); A.call('fy', 'rr'); A.jge('sl', 's', 'rw1'); A.mov('lv', k(0))
    A.label('rw1'); A.lev('lv'); A.mov('u', k(4095)); A.shr('w', 'c', 1); A.andr('t', 'i', k(1)); A.jz('t', 'rw2'); A.neg('u', 'u'); A.neg('w', 'w')
    A.label('rw2'); A.jnz('gap', 'rw3'); A.neg('w', 'u'); A.mov('lv', k(0))
    A.label('rw3'); A.sub('t', k(8192), 'u'); A.pt('t', 'y'); A.sub('t', k(8192), 'w'); A.ptx('t'); A.lev('lv'); A.add('t', k(8192), 'w'); A.ptx('t'); A.add('t', k(8192), 'u'); A.ptx('t'); A.jr('rq')

    # ==== a point of a circle: angle a (4 fraction bits) -> y, half-width w
    A.label('polar'); A.shr('t', 'a', 4); A.sin('w', 't'); A.mulf('w', 'w', 'R', 11); A.sub('y', 'yc', 'w')
    A.add('t', 't', k(256)); A.sin('w', 't'); A.mulf('w', 'w', 'R', 11); A.jr('rd')
    # ==== n points of a circle from angle a on
    A.label('arc'); A.call('polar'); A.add('x', 'xc', 'w'); A.pt('x', 'y'); A.add('a', 'a', 'da'); A.djnz('n', 'arc'); A.jr('rr')

    # ==== the n points from p on of a drawing at X, Y; one far below ends the stroke
    A.label('shape'); A.ldm('x', 'p', 'ax'); px('x', 'x', 'sx'); A.add('x', 'x', 'X'); A.ldm('y', 'p', 'ay'); px('t', 'y', 'sy'); A.mov('u', k(0)); A.jlt('y', k(-500), 'sh1'); A.mov('u', 'lv')
    A.label('sh1'); A.lev('u'); A.sub('t', 'Y', 't'); A.pt('x', 't'); A.add('p', 'p', k(1)); A.djnz('n', 'shape'); A.jr('rr')

    # ==== entry i of table tb: a place in a world 2048 px round, x (half px) + u (13 fraction bits), y px above the horizon -> X, Y
    A.label('world'); A.ldm('x', 'i', 'ax', 'tb'); A.ldm('y', 'i', 'ay', 'tb'); A.shl('t', 'x', 14); A.add('t', 't', 'u'); A.shr('t', 't', 13); px('t', 't'); A.add('X', 't', k(8192)); px('t', 'y'); A.sub('Y', 'yh', 't'); A.jr('rd')

    # ==== 16 gains
    A.label('gains'); A.mov('j', k(16))
    A.label('ga1'); A.andr('t', 'gm', k(1)); A.jz('t', 'ga2'); A.mov('t', 'w'); A.label('ga2'); A.out('vz', 't'); A.shr('gm', 'gm', 1); A.djnz('j', 'ga1'); A.jr('rd')

    # ==== heights of a ridge: table ht + (i0 + j and ma), lifted by the light of the picture behind it, taken up slowly
    A.label('lift'); A.mov('x', 'x0'); A.mov('j', k(0))
    A.label('li1'); A.add('i', 'i0', 'j'); A.andr('i', 'i', 'ma'); A.ldm('h', 'i', 'af', 'ht')
    A.sub('t', 'x', k(4096)); A.shr('t', 't', 7); A.mx('t', 't', k(2)); A.mn('t', 't', k(61)); A.ldm('l', 't', 'cam', k(8 * 64)); A.ldm('u', 't', 'cam', k(13 * 64)); A.add('l', 'l', 'u')
    A.mulf('t', 'l', 'LG', 5); A.add('h', 'h', 't'); A.mn('h', 'h', k(255)); A.add('i', 'i', 'sa'); A.ldm('l', 'i', 'st'); A.sub('t', 'h', 'l'); A.shr('t', 't', 3); A.add('l', 'l', 't'); A.sts('l', 'i')
    A.add('x', 'x', 'dx'); A.add('j', 'j', k(1)); A.jlt('j', 'n', 'li1'); A.jr('rr')

    # ==== a range: nr rows, qs / 384 of the height apart, that go with ft; its ridge; its columns
    A.label('mesh'); A.andr('u', 'ft', k(255)); A.mulf('Q', 'u', 'qs', 8); A.shr('n0', 'ft', 8); A.mov('r', k(0))
    A.label('me1'); A.jlt('r', 'nr', 'me2'); A.mov('Q', k(384)); A.mov('lv', 'lr'); A.jmp('me3')
    A.label('me2'); A.sub('t', 'r', 'n0'); A.andr('t', 't', k(7)); A.ldm('t', 't', 'af', f('rank')); A.sub('t', 'ff', 't'); A.shr('t', 't', 3); A.mx('t', 't', k(0)); A.mn('lv', 't', k(20))
    A.sub('t', k(384), 'Q'); A.mn('t', 't', 'Q'); A.mn('t', 't', k(48)); A.mulf('lv', 't', 'lv', 6)
    A.label('me3'); A.lev('lv'); A.mov('x', 'x0'); A.mov('j', k(0))
    A.label('me4'); A.call('knot'); A.pt('x', 'y'); A.add('x', 'x', 'dx'); A.add('j', 'j', k(1)); A.jlt('j', 'n', 'me4')
    A.add('Q', 'Q', 'qs'); A.add('r', 'r', k(1)); A.jge('nr', 'r', 'me1')
    A.shr('t', 'ff', 4); A.mn('t', 't', k(13)); A.lev('t'); A.mov('x', 'x0'); A.mov('j', k(0)); A.mov('Q', k(384))
    A.label('me5'); A.call('knot'); A.pt('x', 'yh'); A.pty('y'); A.add('x', 'x', 'dx'); A.add('j', 'j', k(1)); A.jlt('j', 'n', 'me5'); A.jr('rr')
    A.label('knot'); A.add('t', 'i0', 'j'); A.andr('t', 't', 'ma'); A.ldm('t', 't', 'st', 'sa'); A.mulf('t', 't', 'Q', 5); A.sub('y', 'yh', 't'); A.jr('rd')
    return A


def main():
    A = build()
    package(os.path.join(HERE, '..', 'land_pkg.vhd'),
            ["Neonscape XYZ tables.  GENERATED by gen/nsprog.py; do not edit."], A, runs(),
            [('C_MESH', 'boolean', 'false', ''),
             ('C_SKYLAY', 'integer', '0', ''),
             ('C_VGAIN', 'integer', str(VGAIN), '    -- the gains of the run groups, 16 for each pass'),
             ('C_LAYB', 'integer', '2', '    -- height layers: 2 to the power of'),
             ('C_RUNLUT', 'boolean', 'true', '    -- the run table in logic'),
             ('C_MAXPASS', 'integer', str(MAXPASS), '    -- the picture is drawn at most so many times a field'),
             ('C_CAMGND', 'boolean', 'false', '    -- the camera lies over the screen'),
             ('C_SHEEN', 'boolean', 'true', '    -- bands of light, water')])


if __name__ == '__main__':
    main()
