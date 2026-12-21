#!/usr/bin/env python3
"""Oxbow's river pass in integers, instruction for instruction the arithmetic of oxprog.build() (not its clocks):
the point RAM, the work RAM, the course store and the ports come out bit for bit as the engine leaves them.
River(**ctl).run() = one field's pass.  ctl as oxprog.Machine (k1 .. k6, p12, sw, tid, peak, ltop, lbot).
The step itself is vectorised over the points (numpy) where the engine's order does not matter; the lag down the
chain, the drop / keep / re-step walk, the cut-off scan and the splits run as the engine runs them."""
import os, sys
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import oxprog as P
import oxmodel as mdl
from oxprog import LBASE, XCL, XCH, XSK, XLO
from oxprog import Q, CAP, DMIN, DSPLIT, E80, R0MAX, LAG, UFAC, XLO, XHI, YLO, YHI, JMAX, MGAP, NREL, WR
from oxprog import W_TBL, W_EXP, W_RATE, W_FLR, W_RING, W_BUSY, W_SPL, NSPL

M24 = 0xFFFFFF
LMUL = 8


def s24(v):
    v &= M24
    return v - (1 << 24) if v & 0x800000 else v


def m1(a, b):
    """MUL rnd + MRD 1: round(a x b / 2048), a a 12-bit operand"""
    assert -2048 <= a < 2048, a
    return (a * b + 1024) >> 11


def mf(a, b):
    """MUL + MRD 0"""
    assert -2048 <= a < 2048, a
    r = a * b
    assert -(1 << 23) <= r < (1 << 23), r
    return r


def amb(x, y):
    ax = max(-x, x); ay = max(-y, y)
    mx = max(ax, ay); mn = min(ax, ay)
    return max(mx - (mx >> 3) + (mn >> 1), mx)


def vamb(x, y):
    ax = np.abs(x); ay = np.abs(y)
    mx = np.maximum(ax, ay); mn = np.minimum(ax, ay)
    return np.maximum(mx - (mx >> 3) + (mn >> 1), mx)


def vm1(a, b):
    return (a * b + 1024) >> 11


class River:
    def __init__(self, **ctl):
        xr = P.xram_init()
        self.X = [s24(v) for v in xr[0:256]]
        self.Y = [s24(v) for v in xr[256:512]]
        self.W = [s24(v) for v in xr[512:768]]
        self.cs = P.store_init()
        self.qsin = P.tables()
        self.ports = {}
        X0, _ = P.river_start()
        self.r = dict(hset=0, k1g=P.K1_DEF << 4, k3g=P.K3_DEF << 4, k5g=P.K5_DEF << 4, p12g=P.P12_DEF << 4, pal=0,
                      bal=0, cph=0, ph=0, odo=0, n=len(X0), scan=0, h=5, nvis=6, cool=0, lowc=0, rf=7, lk_on=0,
                      lk_r=0, lk_n=0, lk_x=0, lk_y=0, wdn=0, rlen=0)
        self.c = dict(k1=P.K1_DEF, k2=P.K2_DEF, k3=P.K3_DEF, k4=0, k5=P.K5_DEF, k6=1023, p12=P.P12_DEF, sw=3, tid=14,
                      peak=0, ltop=0, lbot=0)
        self.c.update(ctl)
        self.st = dict(cuts=0, lakes=0, lays=0, splits=0, wd=0, nmin=999, nmax=0)
        self.last = {}

    def sin(self, a):
        a &= 1023; i = a & 255
        if a & 256: i = 255 - i
        v = self.qsin[i]
        return -v if a & 512 else v

    def xld(self, a):
        a &= 1023
        if a < 256: return self.X[a]
        if a < 512: return self.Y[a - 256]
        return self.W[a & 255]

    def xst(self, v, a):
        v = s24(v); a &= 1023
        if a < 256: self.X[a] = v
        elif a < 512: self.Y[a - 256] = v
        else: self.W[a & 255] = v

    def csw(self, v, a):
        self.cs[a & 1023] = v & 0xFFFF

    def out(self, port, v):
        self.ports[P.PORTS[port]] = v & M24

    # ---------------------------------------------------------------- the pass
    def run(self):
        r = self.r; c = self.c; W = self.W
        k1, k2, k3, k4, k5, k6 = (c['k%d' % i] for i in range(1, 7))
        p12, sw, tid = c['p12'], c['sw'], c['tid']
        cls = mdl.TCLASS[tid]
        # K4
        r['pal'] = k4 if k4 < 4 else k4 >> 8
        # K1
        r['k1g'] += ((k1 << 4) - r['k1g']) >> 3
        hw = ((mf(r['k1g'] >> 4, 27) + 512) >> 10) + 4
        hwr = (hw + hw + hw + 2) >> 2
        # K3
        r['k3g'] += ((k3 << 4) - r['k3g']) >> 4
        belt = mf(r['k3g'] >> 4, 330) + 150 * Q
        # K5
        r['k5g'] += ((k5 << 4) - r['k5g']) >> 3
        rw = W[W_RATE + tid]; rc = rw & 4095; scn = rw >> 12
        rate = m1(rc, W[W_EXP + (r['k5g'] >> 8)])
        # P12
        r['p12g'] += ((p12 << 4) - r['p12g']) >> 4
        t = r['p12g'] >> 4
        G = m1(t, 2458) + 666
        amp = mf(t, 80) + 30 * Q
        # K2
        D = mf(85, W[W_EXP + (mf(k2, 40) >> 10)])
        ov = getattr(self, 'ovr', None)                    # test hook: physical values in place of the knobs'
        if ov:
            rate = ov.get('rate', rate); G = ov.get('G', G); belt = ov.get('belt', belt); amp = ov.get('amp', amp)
        kp = m1(G - 512, rate)                             # the pull toward the valley line, x (G - 1) x rate
        r['ph'] = s24(r['ph'] + mf(rc, 143))
        # camera
        if sw & 16:
            r['cph'] = s24(r['cph'] + mf(rc, 54))
            bq = m1(self.sin(r['cph'] >> 14), 1229)
        else:
            num = c['lbot'] - c['ltop']; den = c['lbot'] + c['ltop'] + W[W_FLR + cls]
            sg = num; num = max(num, -num); bq = 0
            for _ in range(11):
                num <<= 1; bq <<= 1
                if num >= den: num -= den; bq += 1
            bq = min(bq, 2047)
            if sg < 0: bq = -bq
        r['bal'] += (bq - r['bal']) >> 4
        ymid = -m1(r['bal'], mf(k6, 250))
        yin = m1(self.sin(r['ph'] >> 14), amp) + ymid
        # edge guard
        pk = c['peak']
        if r['cool']:
            r['cool'] -= 1
        elif pk >= 209:
            r['nvis'] = max(r['nvis'] - 1, 3); r['cool'] = 4; r['lowc'] = 0; self.st['hide'] = self.st.get('hide', 0) + 1
        elif pk >= 150:
            r['lowc'] = 0
        else:
            r['lowc'] += 1
            if r['lowc'] >= 60:
                r['lowc'] = 0; r['nvis'] = min(r['nvis'] + 1, 6)
        # busy regions
        for i in range(10): W[W_BUSY + i] = 0
        for s in range(6): W[W_BUSY + (W[W_RING + 3 * s] & 15)] = 1
        W[W_BUSY + r['rf']] = 1
        if r['lk_on']: W[W_BUSY + r['lk_r']] = 1
        rb = self.alloc()
        # cut-off scan
        n = r['n']
        R = mf(max(n - 204, (r['rlen'] - LBASE) * LMUL, 0), 1741) + 51 * Q
        newlk = 0; lb = 0; lhx = lhy = 0
        X, Y = self.X, self.Y
        hit = None
        for q in range(scn):
            ci = r['scan'] + q
            if ci >= n: ci -= n
            j0 = ci + MGAP; j1 = min(ci + JMAX, n - 1)
            if j1 < j0: continue
            cx = self.xld(ci); cy = self.xld(ci + 256)
            xs = np.array([self.xld(j) for j in range(j0, j1 + 1)], np.int64)
            ys = np.array([self.xld(j + 256) for j in range(j0, j1 + 1)], np.int64)
            dx = xs - cx; dy = ys - cy
            ok = (dx > -R) & (dx < R) & (vamb(dx, dy) < R)
            idx = np.nonzero(ok)[0]
            if len(idx):
                hit = (ci, j0 + int(idx[-1])); break
        self.wdf2 = 0
        if hit is not None:
            ci, best = hit
            self.st['cuts'] += 1
            if sw & 1:
                lb = self.alloc()
                self.em_a = lb * mdl.REG; self.em_k = 0; self.arc = 0; self.skx = XLO
                kx = self.xld(ci); ky = self.xld(ci + 256)
                self.em_lx = (kx + 512) >> 10; self.em_ly = (ky + 512) >> 10
                lhx, lhy = self.em_lx, self.em_ly
                for p in range(ci + 1, best + 1):
                    xn = self.xld(p); yn = self.xld(p + 256)
                    dd = amb(xn - kx, yn - ky)
                    self.arc += dd
                    if self.arc >= E80: self.emit(kx, ky, xn, yn, dd)
                    kx, ky = xn, yn
                newlk = self.em_k
                self.st['lakes'] += 1
            d = ci + 1
            for p in range(best, n):
                self.xst(self.xld(p), d); self.xst(self.xld(p + 256), d + 256); d += 1
            n = d
        r['scan'] += scn
        while r['scan'] >= n: r['scan'] -= n
        # ---- the step
        rhx, rhy, nk = self.step(n, rb, G, rate, belt, ymid, yin, kp)
        w = self.w; nspl = self.nspl; r['rlen'] = nk; nk = min(nk, mdl.REG)
        # splits
        ins = min(nspl, CAP - w); n = w + ins
        if ins >= 1:
            self.st['splits'] += ins
            spl = [W[W_SPL + i] for i in range(ins)]
            src = w - 1; dst = src + ins; jj = ins - 1; sc = spl[jj]
            while True:
                xs = self.xld(src); self.xst(xs, dst); ys = self.xld(src + 256); self.xst(ys, dst + 256)
                if src == sc:
                    dst -= 1
                    self.xst((self.xld(src - 1) + xs) >> 1, dst); self.xst((self.xld(src - 1 + 256) + ys) >> 1, dst + 256)
                    jj -= 1
                    if jj < 0: break
                    sc = spl[jj]
                src -= 1; dst -= 1
        # watchdog
        if self.wdf2 or n < NREL:
            r['wdn'] += 1; self.st['wd'] += 1
            t = -1380 * Q; u = 0
            for i in range(100):
                self.xst(t, i); self.xst(m1(self.sin(u), 100 * Q) + ymid, i + 256)
                t += 28548; u += 31
            n = 100; r['scan'] = 0
        r['n'] = n
        self.st['nmin'] = min(self.st['nmin'], n); self.st['nmax'] = max(self.st['nmax'], n)
        # lay-down
        r['odo'] += rate
        laid = False
        if r['odo'] >= D:
            r['odo'] -= D; r['odo'] = min(r['odo'], D)
            r['h'] += 1
            if r['h'] >= 6: r['h'] = 0
            a = WR + W_RING + 3 * r['h']
            self.xst((nk << 4) + rb, a); self.xst(rhx + 960, a + 1); self.xst(rhy + 540, a + 2)
            r['lk_on'] = 0; newlk = 0; laid = True
            self.st['lays'] += 1
        if newlk >= 1:
            r['lk_on'] = 1; r['lk_r'] = lb; r['lk_n'] = newlk; r['lk_x'] = lhx + 960; r['lk_y'] = lhy + 540
        if not (sw & 1): r['lk_on'] = 0
        # headers
        back = 1 - r['hset']; hb = mdl.HDR + 32 * back
        hwo = hw << 7; hwq = hwr << 7
        sl = r['h'] - 5
        if sl < 0: sl += 6
        vis = 6 - r['nvis']
        for p in range(6):
            a = WR + W_RING + 3 * sl
            q = self.xld(a)
            self.csw(self.xld(a + 1), hb); self.csw(self.xld(a + 2), hb + 1)
            self.csw(mf(q & 15, mdl.REG), hb + 2)
            u = q >> 4 if p >= vis else 0
            self.csw(u + hwo + (p << 12), hb + 3); hb += 4
            sl += 1
            if sl >= 6: sl = 0
        sl = r['h'] - 4
        if sl < 1: sl += 6
        for p in range(6):
            self.out('code%d' % p, sl)
            sl += 1
            if sl >= 7: sl = 1
        self.out('code6', 8); self.out('code7', 8)
        self.csw(r['lk_x'], hb); self.csw(r['lk_y'], hb + 1); self.csw(mf(r['lk_r'], mdl.REG), hb + 2)
        u = r['lk_n'] + hwq if r['lk_on'] >= 1 else 0
        self.csw(u + (6 << 12), hb + 3); hb += 4
        self.csw(rhx + 960, hb); self.csw(rhy + 540, hb + 1); self.csw(mf(rb, mdl.REG), hb + 2)
        self.csw(nk + hwq + (7 << 12), hb + 3)
        self.out('pal', r['pal'])
        r['rf'] = rb
        r['hset'] = back; self.out('hset', back)
        self.last = dict(rate=rate, G=G, belt=belt, ymid=ymid, yin=yin, R=R, D=D, rb=rb, nk=nk, cut=hit, laid=laid,
                         hw=hw, hwr=hwr)

    def alloc(self):
        W = self.W; ar = 0
        while ar < 9 and W[W_BUSY + ar] >= 1: ar += 1
        W[W_BUSY + ar] = 1
        return ar

    def emit(self, kx, ky, xn, yn, dd):
        while True:
            self.arc -= E80
            rem = dd - self.arc
            if dd >> 9 >= 128: f = m1(self.W[W_TBL + min(dd >> 11, 127)], rem >> 2)
            else: f = m1(self.W[W_TBL + (dd >> 9)], rem)
            f = min(m1(543, f), 2047)
            ex = kx + m1(f, xn - kx); ey = ky + m1(f, yn - ky)
            ex = (ex + 512) >> 10; ey = (ey + 512) >> 10
            if ex < XLO or ex >= XHI or ey < YLO or ey >= YHI:
                self.wdf2 = 1
            elif self.em_k < 1 and ex < self.skx:          # the river's head: steps wholly left of the picture skipped
                self.em_lx, self.em_ly = ex, ey
                self.rhx, self.rhy = ex, ey
            else:
                if self.em_k >= mdl.REG: self.x96 = ex if self.x96 is None else min(self.x96, ex)
                if self.em_k < mdl.REG:
                    self.csw(((ex - self.em_lx) & 255) << 8 | ((ey - self.em_ly) & 255), self.em_a)
                self.em_a += 1; self.em_k += 1
                self.em_lx, self.em_ly = ex, ey
            if self.arc < E80: return

    def step(self, n, rb, G, rate, belt, ymid, yin, kp):
        """the forward pass; returns the river's head (integer px about the centre) and its step count"""
        X, Y, W = self.X, self.Y, self.W
        self.wdf2 = 0
        X[n] = X[n + 1] = X[n - 1]; Y[n] = Y[n + 1] = Y[n - 1]
        TBL = np.array(W[W_TBL:W_TBL + 128], np.int64)
        Xa = np.array(X[:n + 2], np.int64); Ya = np.array(Y[:n + 2], np.int64)
        # segments k = 0 .. n (P[k + 1] - P[k]); seg k is "ln" of iteration i = k - 1
        tx = Xa[1:] - Xa[:-1]; ty = Ya[1:] - Ya[:-1]
        ln = vamb(tx, ty)
        lg = (ln >> 9) >= 128                              # over 64 px: the reciprocal at 2-px steps, t / 16
        iv = TBL[np.where(lg, np.minimum(ln >> 11, 127), np.minimum(ln >> 9, 127))]
        sh = np.where(lg, 4, 2)
        ux = vm1(iv, tx >> sh); uy = vm1(iv, ty >> sh)
        assert np.abs(ux).max() < 2048 and np.abs(uy).max() < 2048
        uxp = np.concatenate([[0], ux[:-1]]); uyp = np.concatenate([[0], uy[:-1]])     # u of the segment before
        t9 = ln >> 9
        lp = np.concatenate([[0], t9[:-1]])
        cr = vm1(uxp, uy) - vm1(uyp, ux)
        v = TBL[np.minimum((lp + t9) >> 1, 127)]
        v = vm1(v, cr)
        assert np.abs(v).max() < 2048
        r2 = np.clip(vm1(v, UFAC), -R0MAX, R0MAX)          # turn at point k (= i + 1), k = 0 .. n
        # iteration i = -1 .. n - 1: r2 = turn i + 1, r0c = turn i, r0p = turn i - 1 (zeros before the chain)
        r0n = r2
        r0c = np.concatenate([[0], r2[:-1]])
        r0p = np.concatenate([[0, 0], r2[:-2]])
        s = (r0p + r0n + r0c + r0c) >> 2
        r1 = np.empty(n + 1, np.int64); acc = 0
        sl = s.tolist()
        for k in range(n + 1):
            acc += m1(LAG, sl[k] - acc); r1[k] = acc
        assert np.abs(r1).max() < 2048
        X9 = vm1(r1, G) - (s >> 2)
        assert np.abs(X9).max() < 2048
        mig = vm1(X9, rate)                                # index k = i + 1
        # points i = 0 .. n - 1 (index k = i + 1 into the per-iteration arrays)
        i = np.arange(n)
        m = np.minimum(n - 1 - i, i)
        mg = mig[1:n + 1].copy()
        tp = m < 10
        mg[tp] = vm1(m[tp] * 205, mg[tp])
        x0 = Xa[:n]; y0 = Ya[:n]
        # u_{i-1} = segment i - 1 (ux index i - 1), u_i = segment i
        ux0 = np.concatenate([[0], ux[:n - 1]]); uy0 = np.concatenate([[0], uy[:n - 1]])
        ux1 = ux[:n]; uy1 = uy[:n]
        # the wall (old y), for points 2 .. n - 2 with m >= 2 (the engine's st_mid path)
        side = y0 - ymid
        wl = (np.abs(side) >= belt) & (i >= 2) & (i <= n - 2)
        if wl.any():
            e = np.abs(side) - belt
            qy = vm1((ux0 + ux1) >> 1, mg)
            outw = np.where(side < 0, qy >= 1, qy < 0)
            sc = wl & outw
            if sc.any():
                g = np.maximum(2047 - vm1(46, e), 0)
                mg = np.where(sc, vm1(g, mg), mg)
        # the pull toward the valley line: (y - ymid) in 2-px units x kp / 2048, kp = (G - 1) x rate / 2048
        pd = (y0 - ymid) >> 11
        assert np.abs(pd).max() < 2048
        pl = vm1(pd, kp)
        xn = x0 + vm1((uy0 + uy1) >> 1, mg)
        xn[2:n - 1] = np.clip(xn[2:n - 1], XCL, XCH)       # held off the picture's sides (the watchdog's x range)
        yn = y0 - vm1((ux0 + ux1) >> 1, mg) - pl
        yn1 = (yin + Y[2]) >> 1                            # point 1: y the mean of the inlet and old y2
        xnl = xn.tolist(); ynl = yn.tolist()
        # the walk: drop / keep / split list / re-step (sequential)
        xnl[0] = X[0]; ynl[0] = yin
        if n > 2: ynl[1] = yn1
        xnl[n - 1] = X[n - 1]; ynl[n - 1] = ymid           # the outlet: on the valley line
        self.em_a = rb * mdl.REG; self.em_k = 0; self.arc = 0
        self.em_lx = (xnl[0] + 512) >> 10; self.em_ly = (ynl[0] + 512) >> 10
        self.rhx, self.rhy = self.em_lx, self.em_ly; self.skx = XSK; self.x96 = None
        X[0] = xnl[0]; Y[0] = ynl[0]
        w = 1; nspl = 0; kx, ky = xnl[0], ynl[0]
        for p in range(1, n):
            a, b = xnl[p], ynl[p]
            dd = amb(a - kx, b - ky)
            if p < n - 1 and dd < DMIN: continue
            X[w] = a; Y[w] = b; w += 1
            if dd >= DSPLIT and nspl < NSPL:
                W[W_SPL + nspl] = w - 1; nspl += 1
            self.arc += dd
            if self.arc >= E80: self.emit(kx, ky, a, b, dd)
            kx, ky = a, b
        self.w = w; self.nspl = nspl; self.skx = XLO
        return self.rhx, self.rhy, self.em_k
