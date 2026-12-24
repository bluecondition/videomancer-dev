#!/usr/bin/env python3
"""Bishop II XYZ: the per-field microprogram, the tables and the package.  Run it to write ../bishop2_xyz_pkg.vhd.

Derived from Bishop II's b2prog.py; the mesh, the assembler and the emulator are Bishop II's own files (../../../bishop2/gen).
Once a field the engine reads the controls, runs the head's life (blink, glances, speech, sway), blends the morphs
into the 62 moved vertices, and writes the matrix: screen x, screen y, depth, how far a vertex faces the viewer (a row
for the front of the head, the back, the neck) and how far it faces the lamp (three more).  Angles are 65536 to a turn,
sines and rotation entries Q.11, positions quarter px.
"""
import math, os, sys
sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, '..', '..', '..', 'bishop2', 'gen'))
from b2asm import Asm, CTLR
from b2emu import Emu, s24, sx
import b2model as mdl

M0, P0, M1, NV = mdl.M0, mdl.P0, mdl.M1, mdl.NV
IR1 = mdl.MESH['IR1']
NMOV = M1 - M0
DIST = 2600.0
RX, RY, RZ, RZB = 198.0, 306.0, 215.0, 235.0
NRX, NRZ, NZC = 112.0, 104.0, -42.0
C_MOV = 36                                     # register file: 9 rows of 4 (m0, c, m1, m2), then the moved vertices
SCALE = 1280                                   # beam units (8192 to the square) = quarter px x SCALE / 512
LAMP_Y = -0.35                                 # the lamp hangs this far above the eyes
AMBIENT, LAMP = 18, 0.72                       # of 63: a line seen edge-on by the lamp; the lamp's strength


def tables():
    qsin = [int(round(2047 * math.sin((i + 0.5) * 2 * math.pi / 1024))) for i in range(256)]
    base = list(mdl.BASE)
    return qsin, base, list(mdl.MORPH)


def norm_scales():
    """1 / the typical length of the unnormalised normal, per class, so a facing value reads like a cosine"""
    V = mdl.MESH['V']; grp = mdl.MESH['grp']; acc = {0: [], 1: [], 2: []}
    for (x, y, z), g in zip(V, grp):
        if g == 'neck': acc[2].append(math.hypot(x / NRX ** 2, (z - NZC) / NRZ ** 2))
        elif g == 'shell' and z <= 0: acc[1].append(math.sqrt((x / RX ** 2) ** 2 + (y / RY ** 2) ** 2 + (z / RZB ** 2) ** 2))
        else: acc[0].append(math.sqrt((x / RX ** 2) ** 2 + (y / RY ** 2) ** 2 + (max(z, 1) / RZ ** 2) ** 2))
    med = lambda l: sorted(l)[len(l) // 2]
    return [1 / med(acc[k]) for k in range(3)]


def build():
    A = Asm()
    S0, S1, S2 = norm_scales()
    kf = lambda s, r: int(round(40960 * s / r ** 2))
    # ---- register file: the matrix and the moved vertices first (the transform reads them at fixed places)
    MAT = A.block('mat', 36, [0, 0, 0, 0] * 3 + [0, -1, 0, 0] * 6)
    mv0 = []
    for s in range(M0, M1):
        b = mdl.BASE[s]; mv0.append(((sx(b >> 10, 10) * 4) & 0xFFF) << 12 | ((sx(b, 10) * 4) & 0xFFF))
    MOV = A.block('mov', NMOV, mv0)
    assert MAT == 0 and MOV == C_MOV
    k = A.k
    for n, v in (('nb', 18432), ('bt', -1), ('ns', 5376), ('nsyl', 20), ('rx', 0x5A7), ('rw', 0x3C6EF)):
        A.reg(n, v)
    m = lambda i: MAT + i
    # temporaries that never live at the same time share a register
    for a, b in (('rc', 'i8'), ('rb', 'ix'), ('vx', 'x'), ('vy', 'y'), ('vs', 'ptr'), ('act', 'w'),
                 ('arg', 'vs_')):
        A.reg(a); A.alias(b, a)

    A.label('top')
    for n in ('k1', 'k2', 'k3', 'k4', 'k5', 'k6', 'p12', 'sw'): A.ctl(n, n)

    # ---- random numbers: a Weyl sequence stirred by the knobs, squared
    A.add('rw', 'rw', k(0x61C9)); A.add('rw', 'rw', 'k1'); A.add('rw', 'rw', 'p12')
    A.mulf('t', 'rx', 'rx'); A.shr('t', 't', 5); A.add('rx', 't', 'rw')
    A.andr('rA', 'rx', k(1023)); A.shr('t', 'rx', 10); A.andr('rB', 't', k(1023))

    # ---- blink
    A.shr('t', 'k5', 2); A.shr('u', 'k5', 3); A.add('t', 't', 'u'); A.add('t', 't', k(64)); A.sub('nb', 'nb', 't')
    A.jge('bt', k(0), 'blinking')
    A.jlt('k5', k(21), 'blink_done')
    A.jge('nb', k(0), 'blink_done')
    A.mov('bt', k(0)); A.mulf('t', 'rA', k(54)); A.add('nb', 't', k(18432))
    A.label('blinking')
    A.add('bt', 'bt', k(1)); A.mulf('t', 'bt', k(51)); A.sin('bl', 't'); A.shr('bl', 'bl', 1)
    A.jlt('bt', k(10), 'blink_done')
    A.mov('bt', k(-1)); A.mov('bl', k(0))
    A.label('blink_done')

    # ---- where the eyes go and what the jaw does: by itself (Osc) or from the picture (Video)
    A.andr('t', 'sw', k(16)); A.jnz('t', 'video')
    A.shr('t', 'k5', 2); A.shr('u', 'k5', 3); A.add('t', 't', 'u'); A.shr('u', 'k5', 5); A.add('t', 't', 'u')
    A.add('t', 't', k(77)); A.sub('ns', 'ns', 't')
    A.jge('ns', k(0), 'sac_done')
    A.sub('t', 'rA', k(512)); A.mulq('tgx', 't', 'k5'); A.shl('tgx', 'tgx', 1)
    A.sub('t', 'rB', k(512)); A.mulq('tgy', 't', 'k5'); A.shl('tgy', 'tgy', 1)
    A.mulf('t', 'rA', k(24)); A.add('ns', 't', k(5376))
    A.label('sac_done')
    A.sub('nsyl', 'nsyl', k(1))
    A.jge('nsyl', k(0), 'src_done')
    A.shr('t', 'rB', 2); A.sub('t', 'rB', 't'); A.add('jawT', 't', k(256))
    A.jge('rA', k(225), 'syl1'); A.mov('jawT', k(0))
    A.label('syl1')
    A.shr('t', 'rB', 7); A.shr('u', 'rA', 8); A.add('t', 't', 'u'); A.add('nsyl', 't', k(5))
    A.jge('rB', k(61), 'src_done')
    A.shr('t', 'rA', 4); A.add('nsyl', 'nsyl', 't'); A.add('nsyl', 'nsyl', k(30))
    A.jmp('src_done')
    A.label('video')
    A.ctl('vx', 'camx'); A.ctl('vy', 'camy'); A.ctl('vs', 'cams')
    for cur, prv in (('vs', 'pvs'), ('vx', 'pvx'), ('vy', 'pvy')):       # how much the light moved
        A.sub('t', cur, prv); A.neg('u', 't'); A.mx('t', 't', 'u'); A.mov(prv, cur)
        if cur == 'vs': A.mov('act', 't')
        else: A.add('act', 'act', 't')
    A.jlt('vs', k(16), 'dark')
    A.add('vs', 'vs', k(8192))               # a floor under the light, so a dark picture fades the response out
    A.label('vnorm')                         # everything halved until the light is 1024 .. 2047
    A.jlt('vs', k(2048), 'vnormd')
    A.shr('vs', 'vs', 1); A.shr('vx', 'vx', 1); A.shr('vy', 'vy', 1); A.shr('act', 'act', 1); A.jmp('vnorm')
    A.label('vnormd')
    A.sub('u', k(3071), 'vs'); A.neg('v', 'k6')
    A.mulq('t', 'vx', 'u'); A.shl('t', 't', 2); A.mn('t', 't', k(1023)); A.mx('t', 't', k(-1023)); A.mulq('tgx', 't', 'v')
    A.mulq('t', 'vy', 'u'); A.shl('t', 't', 2); A.mn('t', 't', k(1023)); A.mx('t', 't', k(-1023)); A.mulq('tgy', 't', 'v')
    A.mn('act', 'act', k(2047)); A.mulf('t', 'act', 'u'); A.shr('t', 't', 5); A.mn('jawT', 't', k(1023))
    A.jmp('src_done')
    A.label('dark')
    A.mov('tgx', k(0)); A.mov('tgy', k(0)); A.mov('jawT', k(0))
    A.label('src_done')
    A.sub('t', 'tgx', 'G'); A.shr('t', 't', 2); A.add('G', 'G', 't')
    A.sub('t', 'tgy', 'Gy'); A.shr('t', 't', 2); A.add('Gy', 'Gy', 't')
    A.sub('t', 'jawT', 'jaw'); A.shr('u', 't', 1); A.shr('t', 't', 3); A.sub('u', 'u', 't'); A.add('jaw', 'jaw', 'u')
    A.mulf('t', 'G', k(22)); A.shr('gxo', 't', 9); A.shr('gyo', 'Gy', 6)
    # the head leans after the eyes when it watches the picture
    A.mov('t', k(0)); A.andr('u', 'sw', k(16)); A.jnz('u', 'yp1'); A.jmp('yp2')
    A.label('yp1'); A.shl('t', 'G', 2); A.shr('u', 'G', 1); A.sub('t', 't', 'u')
    A.label('yp2'); A.sub('t', 't', 'yawP'); A.shr('t', 't', 4); A.add('yawP', 'yawP', 't')

    # ---- mouth: K1 closes or opens it, speech and the picture work the jaw
    A.shl('t', 'k1', 4); A.sub('t', 't', 'k1F'); A.shr('t', 't', 2); A.add('k1F', 'k1F', 't'); A.shr('k1s', 'k1F', 4)
    A.mulf('jc', 'jaw', 'k6'); A.shr('jc', 'jc', 10); A.shr('t', 'jc', 2); A.add('jc', 'jc', 't')
    A.shl('open', 'k1s', 1); A.sub('open', 'open', k(1024)); A.add('open', 'open', 'jc'); A.mn('open', 'open', k(1536))
    A.neg('t', 'open'); A.mx('wM', 't', k(0)); A.mx('wJ', 'open', k(0))

    # ---- expression: K4 crossfades neutral, happy, sad, angry, surprised
    A.shr('eb', 'k4', 8); A.mn('eb', 'eb', k(3)); A.shl('t', 'eb', 8); A.sub('ef', 'k4', 't')
    A.shl('wB', 'ef', 2); A.sub('wA', k(256), 'ef'); A.shl('wA', 'wA', 2)
    A.jnz('eb', 'ex1'); A.mov('wA', k(0))
    A.label('ex1'); A.add('oA', 'eb', k(1)); A.add('oB', 'eb', k(2))

    # ---- angles: Turn and Nod glide to the knobs; Life adds the sway
    A.sub('t', 'p12', k(512)); A.mulf('t', 't', k(1820)); A.sub('t', 't', 'yawF'); A.shr('t', 't', 2); A.add('yawF', 'yawF', 't')
    A.add('p1', 'p1', k(87)); A.add('p2', 'p2', k(226)); A.add('p3', 'p3', k(64)); A.add('p4', 'p4', k(40))
    A.shr('t', 'k5', 4); A.add('amp', 'k5', 't')
    A.shr('t', 'p1', 6); A.sin('s', 't'); A.mulq('a', 's', 'amp')
    A.shr('t', 'k5', 2); A.shr('u', 'k5', 3); A.add('amp', 't', 'u')
    A.shr('t', 'p2', 6); A.sin('s', 't'); A.mulq('b', 's', 'amp')
    A.shr('yaw', 'yawF', 6); A.add('yaw', 'yaw', 'a'); A.add('yaw', 'yaw', 'b'); A.add('yaw', 'yaw', 'yawP')
    A.sub('t', 'k2', k(512)); A.mulf('t', 't', k(683)); A.sub('t', 't', 'pitF'); A.shr('t', 't', 2); A.add('pitF', 'pitF', 't')
    A.shr('t', 'p3', 6); A.add('t', 't', k(163)); A.sin('s', 't'); A.shr('amp', 'k5', 1); A.mulq('a', 's', 'amp')
    A.shr('pit', 'pitF', 6); A.add('pit', 'pit', 'a'); A.shr('t', 'jc', 2); A.add('pit', 'pit', 't')
    A.shr('t', 'jc', 4); A.add('pit', 'pit', 't')
    A.shr('t', 'p4', 6); A.add('t', 't', k(326)); A.sin('s', 't'); A.shr('amp', 'k5', 4); A.shr('u', 'k5', 7)
    A.add('amp', 'amp', 'u'); A.mulq('sr', 's', 'amp')
    for ang, off, dst in (('yaw', 0, 'sy'), ('yaw', 16384, 'cy'), ('pit', 0, 'sp'), ('pit', 16384, 'cp')):
        if off: A.add('arg', ang, k(off))
        else: A.mov('arg', ang)
        A.call('sinterp', 'ret'); A.mov(dst, 'res')

    # ---- the rotation (yaw, then nod, then a small roll) and the matrix rows
    A.mulq('ra', 'sp', 'sy'); A.mulq('rb', 'sp', 'cy'); A.mulq('rc', 'cp', 'sy'); A.mulq('rd', 'cp', 'cy')
    A.mulq('t', 'sr', 'ra'); A.sub('r00', 'cy', 't')
    A.mulq('t', 'sr', 'cp'); A.neg('r01', 't')
    A.mulq('t', 'sr', 'rb'); A.add('r02', 'sy', 't')
    A.mulq('t', 'sr', 'cy'); A.add('r10', 'ra', 't')
    A.mulq('t', 'sr', 'sy'); A.sub('r12', 't', 'rb')
    A.neg('r20', 'rc')
    for i, src in ((0, 'r00'), (2, 'r01'), (3, 'r02'), (4, 'r10'), (6, 'cp'), (7, 'r12')): A.mulq(m(i), k(SCALE), src)
    kw = k(int(round(2048 / DIST * 1024)))
    A.mul(kw, 'r20'); A.mrd(m(8), 1); A.mul(kw, 'sp'); A.mrd(m(10), 1); A.mul(kw, 'rd'); A.mrd(m(11), 1)
    A.mul(k(kf(S0, RX)), 'r20'); A.mrd(m(12), 1); A.mul(k(kf(S0, RY)), 'sp'); A.mrd(m(14), 1)
    A.mul(k(kf(S0, RZ)), 'rd'); A.mrd(m(15), 1)
    A.mul(k(kf(S1, RX)), 'r20'); A.mrd(m(16), 1); A.mul(k(kf(S1, RY)), 'sp'); A.mrd(m(18), 1)
    A.mul(k(kf(S1, RZB)), 'rd'); A.mrd(m(19), 1)
    A.mul(k(kf(S2, NRX)), 'r20'); A.mrd(m(20), 1); A.mul(k(kf(S2, NRZ)), 'rd'); A.mrd(m(23), 1)
    A.mulf('t', m(23), k(int(round(-NZC * 4)))); A.add(m(21), 't', k(6554))
    for i in (13, 17): A.init[m(i)] = 6554

    # ---- the lamp: K3 carries it from the left (glided), its direction turned into the head's own frame, and its rows
    A.sub('t', 'k3', k(512)); A.shl('t', 't', 5); A.sub('t', 't', 'lF'); A.shr('t', 't', 2); A.add('lF', 'lF', 't')
    A.shr('a', 'lF', 6); A.sin('lx', 'a'); A.add('a', 'a', k(256)); A.sin('lz', 'a')
    kn = 1 / math.hypot(1, LAMP_Y)              # a unit vector: a longer one would overflow the multiplier's 12 bits
    A.mulq('lx', 'lx', k(int(2047 * kn))); A.mulq('lz', 'lz', k(int(2047 * kn)))
    for p, q, r, dst in (('r00', 'r10', 'r20', 'Lx'), ('r01', 'cp', 'sp', 'Ly'), ('r02', 'r12', 'rd', 'Lz')):
        A.mulq('t', 'lx', p); A.mulq('u', k(int(round(2047 * LAMP_Y * kn))), q); A.add('t', 't', 'u')
        A.mulq('u', 'lz', r); A.add(dst, 't', 'u')
    kl = lambda s, r: k(int(round(40960 * LAMP * s / r ** 2)))
    A.mulq(m(24), kl(S0, RX), 'Lx'); A.mulq(m(26), kl(S0, RY), 'Ly'); A.mulq(m(27), kl(S0, RZ), 'Lz')
    A.mulq(m(28), kl(S1, RX), 'Lx'); A.mulq(m(30), kl(S1, RY), 'Ly'); A.mulq(m(31), kl(S1, RZB), 'Lz')
    A.mulq(m(32), kl(S2, NRX), 'Lx'); A.mulq(m(35), kl(S2, NRZ), 'Lz')
    A.mulf('t', m(35), k(int(round(-NZC * 4)))); A.add(m(33), 't', k(AMBIENT << 11))
    for i in (25, 29): A.init[m(i)] = AMBIENT << 11

    # ---- the moved vertices: base + up to four morphs (mouth or jaw, eyelids, two expressions) + the gaze
    A.mov('oM', k(0)); A.mov('wMJ', 'wM'); A.jlt('open', k(0), 'vl0'); A.mov('oM', k(6)); A.mov('wMJ', 'wJ')
    A.label('vl0')
    A.mov('vs_', k(M0)); A.mov('i8', k(0)); A.mov('ix', k(MOV))
    A.label('vloop')
    A.ldm('x', 'vs_', 'bx'); A.shl('x', 'x', 2); A.ldm('y', 'vs_', 'by'); A.shl('y', 'y', 2)
    for o, w in (('oM', 'wMJ'), (k(1), 'bl'), ('oA', 'wA'), ('oB', 'wB')):
        A.add('ptr', 'i8', o); A.mov('w', w); A.call('apply', 'ret')
    A.jge('vs_', k(IR1), 'vl1'); A.add('x', 'x', 'gxo'); A.add('y', 'y', 'gyo')
    A.label('vl1')
    A.andr('t', 'y', k(4095)); A.shl('t', 't', 12); A.andr('u', 'x', k(4095)); A.add('t', 't', 'u'); A.stx('t', 'ix')
    A.add('vs_', 'vs_', k(1)); A.add('i8', 'i8', k(8)); A.add('ix', 'ix', k(1)); A.jlt('vs_', k(M1), 'vloop')

    A.wait()
    A.jmp('top')

    # ---- subroutines
    A.label('sinterp')                      # res = 2047 sin(arg), arg 65536 to a turn, between table steps too
    A.sub('a', 'arg', k(32)); A.shr('t', 'a', 6); A.andr('u', 'a', k(63))
    A.sin('s', 't'); A.add('t', 't', k(1)); A.sin('v', 't'); A.sub('v', 'v', 's')
    A.mulf('v', 'v', 'u'); A.shr('v', 'v', 6); A.add('res', 's', 'v'); A.jr('ret')
    A.label('apply')                        # x, y += morph word [ptr] * w
    A.jnz('w', 'ap1'); A.jr('ret')
    A.label('ap1')
    A.ldm('t', 'ptr', 'mdx'); A.mulq('t', 't', 'w'); A.add('x', 'x', 't')
    A.ldm('t', 'ptr', 'mdy'); A.mulq('t', 't', 'w'); A.add('y', 'y', 't'); A.jr('ret')
    return A


def machine(**ctl):
    """engine only: emu.run() is a field; ctl as in Bishop II (k1 .. k6, p12, sw, camx, camy, cams)"""
    c = dict(k1=430, k2=540, k3=256, k4=150, k5=760, k6=1023, p12=650, sw=0, camx=0, camy=0, cams=0); c.update(ctl)
    A = build(); q, base, morph = tables()
    return A, Emu(A.words(), A.rf_init(), q, morph, base, {CTLR[n]: v for n, v in c.items()})


# ---------------------------------------------------------------- the trails
def trails():
    """the 809 edges (both halves) as smooth trails: at every vertex the two edges that go straightest on are joined.
    A word: vertex [8:0], a trail starts here [9], the edge that ends here is a facet [10]"""
    E = []
    for e in range(mdl.NE):
        t = mdl.TOPO[e]; a = t & 511; b = t >> 9 & 511; g = t >> 19 & 3
        for side in range(2 if t >> 18 & 1 else 1): E.append((mdl.f_mir(a, side), mdl.f_mir(b, side), g))
    def pos(i):
        b = mdl.BASE[i & 255]; x, y, z = sx(b, 10), sx(b >> 10, 10), sx(b >> 20, 10); return (-x if i >> 8 else x, y, z)
    inc = {}
    for j, (a, b, g) in enumerate(E): inc.setdefault(a, []).append(j); inc.setdefault(b, []).append(j)
    def dirv(j, v):
        a, b, _ = E[j]; p, q = pos(v), pos(b if a == v else a); d = [q[i] - p[i] for i in range(3)]
        n = math.sqrt(sum(c * c for c in d)) or 1; return [c / n for c in d]
    mate = {}                                  # (edge, vertex) -> the edge that goes on from there
    for v, js in inc.items():
        P = []
        for i in range(len(js)):
            for j in range(i):
                c = sum(p * q for p, q in zip(dirv(js[i], v), dirv(js[j], v)))
                P.append((c + (0 if (E[js[i]][2] == 1) == (E[js[j]][2] == 1) else 1), js[i], js[j]))
        used = set()
        for c, i, j in sorted(P):
            if i not in used and j not in used: used |= {i, j}; mate[(i, v)] = j; mate[(j, v)] = i
    done = set(); T = []
    def walk(j, v):
        path = [(v, 1, 0)]
        while j is not None and j not in done:
            done.add(j); a, b, g = E[j]; v = b if a == v else a; path.append((v, 0, g == 1)); j = mate.get((j, v))
        T.append(path)
    for j, (a, b, _) in enumerate(E):
        for v in (a, b):
            if (j, v) not in mate and j not in done: walk(j, v)
    for j, (a, b, _) in enumerate(E):
        if j not in done: walk(j, a)
    assert len(done) == len(E)
    return [v | st << 9 | int(f) << 10 for path in T for v, st, f in path], len(T), len(E)


def main():
    A = build(); words = A.words(); qsin, base, morph = tables(); tr, nt, ne = trails()
    assert len(tr) <= 1024
    def arr(name, tname, vals, digits, per):
        rows = ["        " + ", ".join('x"%0*X"' % (digits, v & ((1 << 4 * digits) - 1)) for v in vals[i:i + per]) for i in range(0, len(vals), per)]
        return ("    type %s is array (0 to %d) of std_logic_vector(%d downto 0);\n    constant %s : %s := (\n%s );\n"
                % (tname, len(vals) - 1, 4 * digits - 1, name, tname, ",\n".join(rows)))
    s = ["-- Copyright (C) 2026 czartroniks", "-- SPDX-License-Identifier: GPL-3.0-only", "--",
         "-- Bishop II XYZ tables.  GENERATED by gen/bxprog.py; do not edit.",
         "", "library ieee;", "use ieee.std_logic_1164.all;", "use ieee.numeric_std.all;", "", "package bishop2_xyz_pkg is",
         "    constant C_NV   : integer := %d;    -- stored vertices" % NV,
         "    constant C_M0   : integer := %d;    -- the moved ones are C_M0 .. C_M1 - 1, the irises first" % M0,
         "    constant C_IR1  : integer := %d;    -- end of the irises" % mdl.MESH['IR1'],
         "    constant C_M1   : integer := %d;" % M1,
         "    constant C_P0   : integer := %d;    -- from here on a stored vertex has a mirror image" % P0,
         "    constant C_MOVA : integer := %d;    -- register file: moved vertex s is at C_MOVA + s (mod 256)" % ((C_MOV - M0) % 256),
         "    constant C_NTR  : integer := %d;    -- trail words: %d edges in %d trails" % (len(tr), ne, nt), ""]
    s.append(arr("C_UCODE", "t_c_ucode", words + [0] * (512 - len(words)), 8, 6))
    s.append(arr("C_RFINIT", "t_c_rfinit", A.rf_init(), 6, 8))
    s.append(arr("C_BASE", "t_c_base", base, 8, 6))
    s.append(arr("C_MORPH", "t_c_morph", morph, 4, 10))
    s.append(arr("C_TRAIL", "t_c_trail", tr + [0] * (1024 - len(tr)), 4, 12))
    s.append(arr("C_QSIN", "t_c_qsin", qsin, 3, 12))
    s.append("end package bishop2_xyz_pkg;\n")
    out = os.path.join(HERE, "..", "bishop2_xyz_pkg.vhd"); open(out, "w").write("\n".join(s))
    print("wrote", os.path.normpath(out), "- program", len(A.code), "words of 512, registers", A.nreg, "of 256, trail words", len(tr), "in", nt, "trails")


if __name__ == '__main__':
    main()
