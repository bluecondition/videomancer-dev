#!/usr/bin/env python3
"""Outrun XYZ: the per-field microprogram and the run table.  Run it to write ../land_pkg.vhd.

Units: the beam's square is 8192 x 8192, y down; x is kept 4096 higher (0 .. 16383), so what lies off the screen keeps
its slope.  Lengths on the ground are cells, 8 fraction bits.  The eye is E cells up; a cell z cells away is c = F / z
units wide; flat ground at z lies E c below the horizon.  Angles are 1024 to a turn.

The ground is a mesh of 16 rows (a cell apart, flying toward the eye) x 29 lanes, each row carried on to both edges of
the screen.  A row keeps its place in the store while it flies ('slot'); the walker is told which slot is the nearest.
"""
import os, sys
sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
from landasm import *

F = 5000                                       # units: the lens
TOP, BOT = 819, 7373                           # the picture, 5 : 4
FAR = 64                                       # cells: where the lanes end
NQ, S = 16, 32                                 # rows, vertices to a row (31 used)
VFAR, VGAIN, VSUN, VLINE, VLOD, VHOR, VNEAR = 512, 544, 576, 610, 674, 700, 992
NLINE, NLOD = 32, 13
MESH = CAMGND = True
MAXPASS = 7


def runs():                                    # gain groups 0 .. 7; a tunnel's ceiling is the ground drawn a second time, mirrored
    r = []
    for q in range(NQ):                        # rows, the nearest first: each writes the height layer the next one reads
        r.append(run_word(S * q + (30 if q & 1 else 0), q & 1, 30, 0 if q < 14 else q - 13, light=1, mode=1))
    for c in range(1, 30):                     # lanes
        r.append(run_word(VFAR + c, 3, 17, 3, light=1, mode=2) if c & 1 else run_word(VNEAR + c, 2, 17, 3, light=1, mode=2))
    return r + [run_word(VHOR, 0, 1, 4, mode=3), run_word(VLOD, 0, 2 * NLOD - 1, 5, alt=1, light=1, mode=3),
                run_word(VSUN, 0, 32, 6, mode=3), run_word(VLINE, 0, 2 * NLINE - 1, 7, alt=1, mode=3)]


def build():
    A = Asm(9); k = A.k
    for n, v in (('s1', 0), ('g1', 256 << 4), ('g2', 460 << 4), ('g3', 626 << 4), ('g5', 591 << 4), ('gp', 590 << 4), ('fl', 0x34000), ('so', 0)): A.reg(n, v)

    A.label('top')
    for n in ('k1', 'k2', 'k3', 'k4', 'k5', 'k6', 'p12', 'sw', 'tick'): A.ctl(n, n)
    for g, c in (('g1', 'k1'), ('g2', 'k2'), ('g3', 'k3'), ('g5', 'k5'), ('gp', 'p12')):
        A.shl('t', c, 4); A.sub('t', 't', g); A.shr('t', 't', 3); A.add(g, g, 't')
    A.andr('rad', 'sw', k(2)); A.andr('tun', 'sw', k(4)); A.andr('stp', 'sw', k(8))

    # ---- flight: 16 cells a second at both ends of K4, square law, still in the middle (fl: cells, 16 fraction bits)
    A.sub('v', 'k4', k(512)); A.neg('a', 'v'); A.mx('a', 'a', 'v'); A.sub('a', 'a', k(10)); A.mx('a', 'a', k(0))
    A.mulf('t', 'a', 'a', 7); A.mulf('t', 't', 'tick', 5)
    A.jge('v', k(0), 'fwd'); A.neg('t', 't')
    A.label('fwd'); A.add('fl', 'fl', 't')
    A.shr('t', 'tick', 1); A.add('so', 'so', 't')                               # the sun's lines: one place in two seconds

    # ---- the eye, the horizon, the near edge of the ground
    A.mov('dn', k(5028256)); A.add('dd', 'g1', k(3280)); A.call('div', 'rd'); A.mov('E', 'dn')          # 6 .. 1 cells
    A.shr('t', 'g3', 3); A.mulf('t', 't', k(1638), 10); A.sub('yh', k(5735), 't'); A.sub('dd', k(BOT), 'yh')
    A.jz('tun', 'tu2')                                                          # Tunnel: a quarter of the travel; the ceiling reaches the top
    A.sub('t', 'yh', k(4096)); A.shr('t', 't', 2); A.add('yh', 't', k(4096))
    A.sub('dd', k(BOT), 'yh'); A.sub('t', 'yh', k(TOP)); A.mx('dd', 'dd', 't')
    A.label('tu2')
    A.mulf('dn', 'E', k(1250)); A.shl('dn', 'dn', 2); A.call('div', 'rd'); A.mov('zb', 'dn')
    A.shr('t', 'fl', 8); A.andr('fr', 't', k(255))
    A.add('t', 'zb', 'fr'); A.andr('fp', 't', k(255)); A.shr('k0', 't', 8); A.add('k0', 'k0', k(1))     # the nearest row; how far the rows are on their cell
    A.shr('t', 'fl', 15); A.shr('t', 't', 1); A.add('t', 't', 'k0'); A.andr('s0', 't', k(15))
    A.add('t', 'yh', 'yh'); A.out('axis', 't')
    # rows that go behind the eye come back at the far end (or the other way): their places are put out until they are
    # rewritten, so that no lane runs to a place that still holds the old row
    A.sub('t', 's0', 's1'); A.add('t', 't', k(8)); A.andr('t', 't', k(15)); A.sub('n', 't', k(8)); A.mov('a', 's1'); A.jge('n', k(0), 'mk1')
    A.neg('n', 'n'); A.mov('a', 's0')
    A.label('mk1'); A.mov('s1', 's0'); A.xy(k(8192), k(8191)); A.jz('n', 'mk5')
    A.label('mk2'); A.andr('a', 'a', k(15)); A.shl('t', 'a', 5); A.out('va', 't'); A.mov('j', k(31))
    A.label('mk4'); A.end(); A.djnz('j', 'mk4')
    A.add('a', 'a', k(1)); A.djnz('n', 'mk2')
    A.label('mk5')
    A.shl('t', 's0', 1); A.jz('tun', 'fl2'); A.add('t', 't', k(1)); A.label('fl2'); A.out('flags', 't')

    # ---- the camera's range; a picture without any (black, or none) leaves the lines alone
    A.ctl('ch', 'camh'); A.ctl('cl', 'caml'); A.sub('ch', 'ch', 'cl')
    A.sub('t', 'ch', k(8)); A.shl('t', 't', 4); A.mn('t', 't', k(256)); A.mx('pr', 't', k(0))
    A.mx('dd', 'ch', k(33)); A.mov('dn', k(1020)); A.call('div', 'rd'); A.shl('t', 'dn', 8); A.add('t', 't', 'cl'); A.out('crange', 't')
    A.mulf('ke', 'k6', 'pr', 8); A.mulf('t', 'ke', k(44), 10); A.out('light', 't'); A.mulf('LG', 'ke', k(1528), 10)

    # ---- the hills: depth 0 .. 1.5 cells and spread 0 .. 1/2 turn a cell, both square laws
    A.shr('t', 'gp', 4); A.mulf('t', 't', 't', 11); A.shr('u', 't', 2); A.sub('D', 't', 'u')
    A.shr('t', 'g5', 4); A.mulf('sp', 't', 't', 11)
    A.shr('ph', 'fl', 9)
    A.mov('zc', k(0)); A.jz('rad', 'r2'); A.neg('sp', 'sp'); A.mulf('zc', 'E', k(1055), 8)              # ripples from a point 200 px below the horizon
    A.label('r2')

    # ---- gains of the run groups: the ceiling's, then the first pass's
    A.shr('t', 'fp', 6); A.add('u', 't', k(4)); A.out('va', k(VGAIN + 16)); A.call('gnd', 'rd')
    for _ in range(4): A.out('vz', k(0))
    A.out('va', k(VGAIN)); A.call('gnd', 'rd')
    A.mov('t', k(0)); A.mov('u', k(0)); A.jnz('tun', 'g1_'); A.mov('t', k(5)); A.mov('u', k(8))
    A.label('g1_'); A.out('vz', 't'); A.out('vz', 'u')
    A.mov('t', k(8)); A.jge('g2', k(24 * 16), 'g3_'); A.mov('t', k(0))
    A.label('g3_'); A.out('vz', 't'); A.out('vz', 't')

    # ---- the rows: 1, 0, 2, 3 .. 15 (a run that has begun with the old order ends before a changed row is written)
    A.mov('q', k(1))
    A.label('rows')
    A.shl('t', 'q', 8); A.add('t', 't', k(256)); A.sub('zr', 't', 'fp'); A.add('z', 'zb', 'zr')
    A.shr('t', 'zr', 8); A.shr('u', 'zr', 10); A.add('t', 't', 'u'); A.sub('lv', k(31), 't')
    A.sub('t', k(4096), 'zr'); A.shr('t', 't', 2); A.mulf('t', 't', k(205), 8); A.mn('gq', 't', k(256))       # the last five rise out of the plain
    A.add('t', 'q', 's0'); A.andr('t', 't', k(15)); A.shl('sa', 't', 5); A.out('va', 'sa')
    A.call('row', 'rr')
    A.jge('q', k(2), 'rwn'); A.jz('q', 'rw0'); A.mov('q', k(0)); A.jmp('rows')
    A.label('rw0'); A.mov('q', k(1))
    A.label('rwn'); A.add('q', 'q', k(1)); A.jlt('q', k(16), 'rows')
    # the near edge of the ground stands on the heights of the nearest row
    A.mov('z', 'zb'); A.mov('lv', k(31)); A.mov('gq', k(256)); A.shl('sa', 's0', 5); A.out('va', k(VNEAR)); A.call('row', 'rr')

    # ---- the lanes' far ends; the sun at the end of the tunnel is as wide as the last row is deep
    A.mov('z', k(FAR * 256)); A.mov('R', k(1580)); A.sub('yc', 'yh', k(510)); A.mov('a0', k(-858)); A.mov('da', k(310)); A.mov('sq', k(158500))
    A.jz('tun', 'f2'); A.add('z', 'zb', k(4096))
    A.label('f2'); A.mov('dn', k(5120000)); A.mov('dd', 'z'); A.call('div', 'rd'); A.mov('c', 'dn')
    A.call('depth', 'rd')
    A.jz('tun', 'f4'); A.shr('t', 's', 3); A.sub('R', 's', 't'); A.mov('yc', 'yh'); A.mov('a0', k(-4096)); A.mov('da', k(512)); A.mov('sq', k(262144))
    A.label('f4')
    A.shl('t', 'c', 4); A.sub('t', 't', 'c'); A.sub('xq', k(32768), 't'); A.add('y', 'yh', 's'); A.out('va', k(VFAR)); A.lev(k(1)); A.mov('j', k(31))
    A.label('fars'); A.shr('t', 'xq', 2); A.pt('t', 'y'); A.add('xq', 'xq', 'c'); A.djnz('j', 'fars')

    # ---- every fourth row goes on to the horizon
    A.out('va', k(VLOD)); A.mov('q', k(4)); A.shr('t', 'fl', 8); A.andr('fr', 't', k(1023))
    A.label('lods')
    A.shl('t', 'q', 10); A.sub('z', 't', 'fr')
    A.mov('dn', k(5120000)); A.mov('dd', 'z'); A.call('div', 'rd'); A.mov('c', 'dn'); A.call('depth', 'rd'); A.add('y', 'yh', 's')
    A.sub('u', 'z', 'zb'); A.sub('u', 'u', k(14 * 256)); A.shr('u', 'u', 5)                              # taking over from the mesh
    A.shr('t', 'E', 2); A.sub('t', 's', 't'); A.sub('t', 't', k(128)); A.shr('t', 't', 4)               # gone where they would run together
    A.mn('u', 'u', 't'); A.mn('u', 'u', k(11)); A.mx('lv', 'u', k(0))
    A.lev('lv'); A.mov('x', k(4096)); A.mov('u', k(12287)); A.andr('t', 'q', k(1)); A.jz('t', 'lo1'); A.mov('x', 'u'); A.mov('u', k(4096))         # to and fro
    A.label('lo1'); A.pt('x', 'y'); A.ptx('u'); A.add('q', 'q', k(1)); A.jlt('q', k(4 + NLOD), 'lods')
    assert VHOR == VLOD + 2 * NLOD
    A.lev(k(18)); A.pt(k(4096), 'yh'); A.ptx(k(12287))

    # ---- the sun: its rim, then its lines, which run down it
    A.out('va', k(VSUN)); A.lev(k(31)); A.mov('a', 'a0'); A.mov('j', k(33))
    A.label('rim'); A.call('polar', 'rd'); A.add('x', k(8192), 'w'); A.pt('x', 'y'); A.add('a', 'a', 'da'); A.djnz('j', 'rim')
    A.shr('t', 'g2', 4); A.sub('t', 't', k(23)); A.mx('dd', 't', k(24)); A.mov('dn', 'sq'); A.call('div', 'rd'); A.mov('da', 'dn')
    A.shr('t', 'so', 7); A.andr('t', 't', k(255)); A.shr('u', 'da', 4); A.mulf('t', 't', 'u', 4); A.sub('a', k(4096), 't')
    A.out('va', k(VLINE)); A.mov('j', k(NLINE))
    A.label('lines'); A.mov('lv', k(0)); A.jge('a0', 'a', 'ln0')
    A.sub('t', k(4096), 'a'); A.shr('t', 't', 8); A.sub('lv', k(28), 't'); A.sub('t', 'a', k(3200)); A.shr('t', 't', 6); A.mx('t', 't', k(0)); A.sub('lv', 'lv', 't'); A.mx('lv', 'lv', k(7))
    A.call('polar', 'rd'); A.andr('t', 'j', k(1)); A.jz('t', 'ln1'); A.neg('w', 'w')
    A.label('ln1'); A.sub('x', k(8192), 'w'); A.add('u', k(8192), 'w')
    A.label('ln0'); A.lev('lv'); A.pt('x', 'y'); A.ptx('u'); A.sub('a', 'a', 'da'); A.djnz('j', 'lines')

    A.wait(); A.jmp('top')

    # ==== dn = dn / dd (dn below 2^23), a bit a turn; the quotient follows the numerator out of the same register
    A.label('div'); A.mov('rem', k(0)); A.mov('n', k(23)); A.shl('dn', 'dn', 1)
    A.label('dv1'); A.add('rem', 'rem', 'rem'); A.jge('dn', k(0), 'dv2'); A.add('rem', 'rem', k(1))
    A.label('dv2'); A.shl('dn', 'dn', 1); A.jlt('rem', 'dd', 'dv3'); A.sub('rem', 'rem', 'dd'); A.add('dn', 'dn', k(1))
    A.label('dv3'); A.djnz('n', 'dv1'); A.jr('rd')

    # ==== the ground's gains: rows 0 .. 13, the two that come out of the distance, the lanes
    A.label('gnd')
    for g in (k(8), 'u', 't', k(8)): A.out('vz', g)
    A.jr('rd')

    # ==== s = E c: how far below the horizon flat ground lies where a cell is c / 4 units wide
    A.label('depth'); A.shr('t', 'c', 6); A.mulf('s', 'E', 't', 4)
    A.andr('t', 'c', k(63)); A.mulf('t', 'E', 't', 10); A.add('s', 's', 't'); A.jr('rd')

    # ==== a point of the sun: angle a (4 fraction bits) -> y, half-width w
    A.label('polar'); A.shr('t', 'a', 4); A.sin('w', 't'); A.mulf('w', 'w', 'R', 11); A.sub('y', 'yc', 'w')
    A.add('t', 't', k(256)); A.sin('w', 't'); A.mulf('w', 'w', 'R', 11); A.jr('rd')

    # ==== a row of 31 vertices at depth z
    A.label('row'); A.lev('lv')
    A.mov('dn', k(5120000)); A.mov('dd', 'z'); A.call('div', 'rd'); A.mov('c', 'dn'); A.call('depth', 'rd')
    A.add('y0', 'yh', 's'); A.shr('c4', 'c', 4)
    A.sub('a', 'z', 'zc'); A.neg('t', 'a'); A.mx('a', 'a', 't'); A.shr('a', 'a', 3); A.mulf('t', 'a', 'sp', 5); A.add('th', 'ph', 't')
    A.shl('t', 'sp', 4); A.add('th', 'th', 't')
    A.mulf('dq', 'D', 'gq', 8); A.mulf('lq', 'LG', 'gq', 8)
    A.shr('t', 'y0', 8); A.mn('t', 't', k(31)); A.shl('cr', 't', 6)
    A.shl('t', 'c', 4); A.sub('xq', k(32768), 't')
    A.mn('xv', 'xq', k(3596 * 4)); A.call('vert', 'rd')
    A.add('xq', 'xq', 'c'); A.add('xq', 'xq', 'c'); A.sub('th', 'th', 'sp'); A.sub('th', 'th', 'sp'); A.mov('j', k(-14))
    A.label('rw1'); A.mov('xv', 'xq'); A.call('vert', 'rd'); A.add('xq', 'xq', 'c')
    A.jlt('j', k(0), 'rw2'); A.add('th', 'th', 'sp'); A.jmp('rw3')
    A.label('rw2'); A.sub('th', 'th', 'sp')
    A.label('rw3'); A.add('j', 'j', k(1)); A.jlt('j', k(15), 'rw1')
    A.add('xq', 'xq', 'c'); A.add('th', 'th', 'sp'); A.mx('xv', 'xq', k(12788 * 4)); A.call('vert', 'rd'); A.jr('rr')

    # ==== one vertex: the wave and the picture's light, taken up slowly, lift it
    A.label('vert')
    A.shr('x', 'xv', 2); A.sub('t', 'x', k(4096)); A.shr('t', 't', 7); A.mx('t', 't', k(0)); A.mn('t', 't', k(63)); A.ldm('t', 't', 'cam', 'cr'); A.shl('t', 't', 4)
    A.ldm('l', 'sa', 'st'); A.sub('t', 't', 'l'); A.shr('t', 't', 3); A.add('l', 'l', 't'); A.sts('l', 'sa'); A.add('sa', 'sa', k(1))
    A.sin('h', 'th'); A.jz('stp', 'vt2'); A.andr('h', 'h', k(-1024)); A.add('h', 'h', k(512))
    A.label('vt2'); A.mulf('h', 'h', 'dq', 11); A.mulf('t', 'l', 'lq', 11); A.add('h', 'h', 't'); A.add('h', 'h', 't')
    A.mulf('t', 'h', 'c4', 6); A.sub('y', 'y0', 't')
    A.pt('x', 'y'); A.jr('rd')
    return A


def main():
    A = build()
    package(os.path.join(HERE, '..', 'land_pkg.vhd'),
            ["Outrun XYZ tables.  GENERATED by gen/orprog.py; do not edit."], A, runs(),
            [('C_MESH', 'boolean', 'true', '    -- the first 512 vertices are a mesh of 16 rows'),
             ('C_SKYLAY', 'integer', '15', '    -- the height layer the sky is tested against'),
             ('C_VGAIN', 'integer', str(VGAIN), '    -- the gains of the run groups, 16 for each pass'),
             ('C_LAYB', 'integer', '4', '    -- height layers: 2 to the power of'),
             ('C_RUNLUT', 'boolean', 'true', '    -- the run table in logic'),
             ('C_MAXPASS', 'integer', str(MAXPASS), '    -- the picture is drawn at most so many times a field'),
             ('C_CAMGND', 'boolean', 'true', '    -- the camera lies on the ground, not over the screen'),
             ('C_SHEEN', 'boolean', 'false', '')])


if __name__ == '__main__':
    main()
