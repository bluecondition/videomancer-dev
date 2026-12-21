#!/usr/bin/env python3
"""Bishop II: the per-field microprogram, its tables, and a Machine that runs engine + model field by field.

Once a field the engine reads the controls, runs the head's life (blink, glances, speech, sway), blends the morphs
into the 62 moved vertices, and writes the turn-and-project matrix and the four colours.  Angles are 65536 to a turn,
sines and rotation entries Q.11, matrix coefficients and morph weights Q.10, positions quarter px.
"""
import math, os, sys
sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from b2asm import Asm, CTLR
from b2emu import Emu, s24, sx
import b2model as mdl

M0, P0, M1, NV = mdl.M0, mdl.P0, mdl.M1, mdl.NV
IR1 = mdl.MESH['IR1']
NMOV = M1 - M0
DIST = 2600.0
RX, RY, RZ, RZB = 198.0, 306.0, 215.0, 235.0
NRX, NRZ, NZC = 112.0, 104.0, -42.0
# palette: Y (8 bit, before the output's luma scale), u = Cr, v = Cb (6 bit about 0); old Bishop's colours
PAL = [("Amber", 202, 13, -16), ("Green", 191, -18, -18), ("Cyan", 232, -18, 13), ("Red", 83, 23, -7),
       ("White", 233, 0, 0), ("Magenta", 142, 23, 18), ("Yellow", 233, 4, -24), ("Blue", 72, -8, 26)]
# class: x scale, y scale (screen px per SVG px), centre x, centre y
CLS = [(1.5, 1.5, 960, 495), (1.5, 0.75, 960, 247), (1.0, 1.0, 640, 330), (0.75, 1.5 * 256 / 1138, 360, 110),
       (0.75, 1.5 * 256 / 960, 360, 132), (0.75, 1.5 * 256 / 576, 360, 220), (0.75, 1.5 * 256 / 480, 360, 264)]
T_CLS, T_PAL = 232, 246
BLACK = 16 << 12 | 32 << 6 | 32


def tables():
    qsin = [int(round(2047 * math.sin((i + 0.5) * 2 * math.pi / 1024))) for i in range(256)]
    base = list(mdl.BASE)
    assert NV <= T_CLS
    f = lambda x, y, z: (x & 1023) | (y & 1023) << 10 | (z & 1023) << 20
    for c, (sxv, syv, cx, cy) in enumerate(CLS):
        base[T_CLS + 2 * c] = f(int(round(sxv * 256)), int(round(syv * 256)), cx // 4)
        base[T_CLS + 2 * c + 1] = f(cy, 0, 0)
    for p, (_, y, u, v) in enumerate(PAL):
        base[T_PAL + p] = f(y, u, v)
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
    MAT = A.block('mat', 24, [0, 0, 0, 0] * 3 + [0, -1, 0, 0] * 3)
    mv0 = []
    for s in range(M0, M1):
        b = mdl.BASE[s]; mv0.append(((sx(b >> 10, 10) * 4) & 0xFFF) << 12 | ((sx(b, 10) * 4) & 0xFFF))
    MOV = A.block('mov', NMOV, mv0)
    assert MAT == mdl.C_MAT and MOV == mdl.C_MOV
    k = A.k
    for n, v in (('c0', BLACK), ('c1', BLACK), ('c2', BLACK), ('c3', BLACK), ('nb', 18432), ('bt', -1), ('ns', 5376),
                 ('nsyl', 20), ('rx', 0x5A7), ('rw', 0x3C6EF)):
        A.reg(n, v)
    m = lambda i: MAT + i
    # temporaries that never live at the same time share a register
    for a, b in (('r00', 'q0'), ('r01', 'q1'), ('r02', 'q2'), ('r10', 'q3'), ('r12', 'kq'), ('r20', 'py'), ('ra', 'pu'),
                 ('rb', 'pv'), ('rc', 'i8'), ('rd', 'ix'), ('vx', 'x'), ('vy', 'y'), ('vs', 'ptr'), ('act', 'w'),
                 ('arg', 'vs_')):
        A.reg(a); A.alias(b, a)

    A.label('top')
    A.out('col0', 'c0'); A.out('col1', 'c1'); A.out('col2', 'c2'); A.out('col3', 'c3')
    for n in ('k1', 'k2', 'k3', 'k4', 'k5', 'k6', 'p12', 'sw', 'cls'): A.ctl(n, n)

    # ---- random numbers: a Weyl sequence stirred by the knobs, squared
    A.add('rw', 'rw', k(0x61C9)); A.add('rw', 'rw', 'k1'); A.add('rw', 'rw', 'p12')
    A.mulf('t', 'rx', 'rx'); A.shr('t', 't', 5); A.add('rx', 't', 'rw')
    A.andr('rA', 'rx', k(1023)); A.shr('t', 'rx', 10); A.andr('rB', 't', k(1023))

    # ---- the timing class's scales and centre
    A.shl('t', 'cls', 1); A.add('t', 't', k(T_CLS))
    A.ldm('Sx', 't', 'bx'); A.shl('Sx', 'Sx', 2); A.ldm('Sy', 't', 'by'); A.shl('Sy', 'Sy', 2)
    A.ldm('pcx', 't', 'bz'); A.shl('pcx', 'pcx', 4)
    A.add('t', 't', k(1)); A.ldm('pcy', 't', 'bx'); A.shl('pcy', 'pcy', 2); A.add('pcy', 'pcy', k(2))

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
    A.mul('Sx', 'r00'); A.mrd(m(0), 1); A.mul('Sx', 'r01'); A.mrd(m(2), 1); A.mul('Sx', 'r02'); A.mrd(m(3), 1)
    A.mul('Sy', 'r10'); A.mrd(m(4), 1); A.mul('Sy', 'cp'); A.mrd(m(6), 1); A.mul('Sy', 'r12'); A.mrd(m(7), 1)
    kw = k(int(round(2048 / DIST * 1024)))
    A.mul(kw, 'r20'); A.mrd(m(8), 1); A.mul(kw, 'sp'); A.mrd(m(10), 1); A.mul(kw, 'rd'); A.mrd(m(11), 1)
    A.mul(k(kf(S0, RX)), 'r20'); A.mrd(m(12), 1); A.mul(k(kf(S0, RY)), 'sp'); A.mrd(m(14), 1)
    A.mul(k(kf(S0, RZ)), 'rd'); A.mrd(m(15), 1)
    A.mul(k(kf(S1, RX)), 'r20'); A.mrd(m(16), 1); A.mul(k(kf(S1, RY)), 'sp'); A.mrd(m(18), 1)
    A.mul(k(kf(S1, RZB)), 'rd'); A.mrd(m(19), 1)
    A.mul(k(kf(S2, NRX)), 'r20'); A.mrd(m(20), 1); A.mul(k(kf(S2, NRZ)), 'rd'); A.mrd(m(23), 1)
    A.mulf('t', m(23), k(int(round(-NZC * 4)))); A.add(m(21), 't', k(6554))
    for i in (13, 17): A.init[m(i)] = 6554

    # ---- flags: skin, facets, and which loops fill (an eye that has turned away does not)
    A.andr('flg', 'sw', k(3)); A.andr('t', 'sw', k(4)); A.jnz('t', 'fl1'); A.jmp('fl3')
    A.label('fl1'); A.add('flg', 'flg', k(16))
    A.jge('yaw', k(10923), 'fl2'); A.add('flg', 'flg', k(4))
    A.label('fl2'); A.jlt('yaw', k(-10923), 'fl3'); A.add('flg', 'flg', k(8))
    A.label('fl3')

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

    # ---- colours: K3 picks one of eight (with a little hysteresis), three line brightnesses, Invert swaps them
    A.shl('t', 'pz', 7); A.sub('t', 't', k(8)); A.jlt('k3', 't', 'pz1'); A.add('t', 't', k(144)); A.jlt('k3', 't', 'pz2')
    A.label('pz1'); A.shr('pz', 'k3', 7)
    A.label('pz2')
    A.add('t', 'pz', k(T_PAL)); A.ldm('py', 't', 'bx'); A.ldm('pu', 't', 'by'); A.ldm('pv', 't', 'bz'); A.sub('py', 'py', k(16))
    A.andr('t', 'sw', k(8)); A.jnz('t', 'inv')
    A.mov('q0', k(0)); A.mov('q1', k(614)); A.mov('q2', k(1270)); A.mov('q3', k(2047)); A.jmp('pal1')
    A.label('inv'); A.mov('q0', k(1024)); A.mov('q1', k(676)); A.mov('q2', k(328)); A.mov('q3', k(0))
    A.label('pal1')
    for q, c in (('q0', 'c0'), ('q1', 'c1'), ('q2', 'c2'), ('q3', 'c3')):
        A.mov('kq', q); A.call('lvl', 'ret'); A.mov(c, 'res')
    A.out('flags', 'flg'); A.out('cx', 'pcx'); A.out('cy', 'pcy')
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
    A.label('lvl')                          # res = the palette colour at brightness kq
    A.mulq('t', 'py', 'kq'); A.add('t', 't', k(16)); A.shl('res', 't', 12)
    A.mulq('t', 'pu', 'kq'); A.add('t', 't', k(32)); A.shl('t', 't', 6); A.add('res', 'res', 't')
    A.mulq('t', 'pv', 'kq'); A.add('t', 't', k(32)); A.add('res', 'res', 't'); A.jr('ret')
    return A


class Machine:
    """engine + hardwired model, field by field.  ctl: k1 .. k6, p12 (0 .. 1023), sw (bit 0 S7 .. bit 4 S11), tid"""
    def __init__(self, **ctl):
        self.A = build()
        self.words = self.A.words()
        self.qsin, self.base, self.morph = tables()
        self.c = dict(k1=430, k2=540, k3=0, k4=150, k5=760, k6=1023, p12=650, sw=2, tid=3, camx=0, camy=0, cams=0)
        self.c.update(ctl)
        ctlmap = {CTLR[n]: (lambda n=n: self.c[n]) for n in ('k1', 'k2', 'k3', 'k4', 'k5', 'k6', 'sw', 'p12', 'camx', 'camy', 'cams')}
        ctlmap[CTLR['cls']] = lambda: mdl.TCLASS[self.c['tid']]
        self.emu = Emu(self.words, self.A.rf_init(), self.qsin, self.morph, self.base, ctlmap)
        self.clocks = 0; self.nfield = 0

    def reg(self, name): return s24(self.emu.rf[self.A.regs[name]])

    def state(self):
        """what the hardwired parts see for the next field"""
        e = self.emu
        return dict(rf=list(e.rf), ports=dict(e.ports), flags=e.ports.get(4, 0),
                    cols=[e.rf[self.A.regs[n]] for n in ('c0', 'c1', 'c2', 'c3')], cls=mdl.TCLASS[self.c['tid']])

    def step(self):
        """one field of the engine"""
        self.clocks = self.emu.run(); self.nfield += 1
        return self.clocks

    def frame(self, W, H, stats=None):
        st = self.state()
        SR = mdl.transform(st['rf'], st['ports'])
        recs = mdl.edges(SR, st['flags'])
        return mdl.render(recs, st['cols'], st['cls'], W, H, stats)


if __name__ == '__main__':
    A = build()
    w = A.words()
    print('program %d words of 512, registers %d of 256' % (len(w), A.nreg))
