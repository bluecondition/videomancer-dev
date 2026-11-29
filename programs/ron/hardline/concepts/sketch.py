#!/usr/bin/env python3
"""Hardline concept sketches: one float frame per concept (NOT RTL models).
Run: videomancer-sdk/tools/vhdl-image-tester/.venv/bin/python programs/ron/hardline/concepts/sketch.py"""
import os, sys
import numpy as np
from PIL import Image, ImageDraw, ImageFilter

W, H, SS = 960, 540, 3
OUT = os.path.dirname(os.path.abspath(__file__))
xs = (np.arange(W * SS) + 0.5) / SS
ys = (np.arange(H * SS) + 0.5) / SS
X, Y = np.meshgrid(xs.astype(np.float32), ys.astype(np.float32))
CX, CY = W / 2, H / 2

def band(p, duty=0.5):
    return np.mod(p, 1.0) < duty

def save(name, ink):
    a = ink.astype(np.float32).reshape(H, SS, W, SS).mean(axis=(1, 3))
    Image.fromarray((a * 255).astype(np.uint8)).save(os.path.join(OUT, name + ".png"))
    return a

def hash2(i, j, seed=0):
    h = (i.astype(np.int64) * 73856093 + j.astype(np.int64) * 19349663 + seed * 83492791) & 0xFFFFFFFF
    h = (h ^ (h >> 13)) * 1274126177 & 0xFFFFFFFF
    return (h ^ (h >> 16)) & 0xFFFF

def cam():
    p = os.path.expanduser("~/flatline_work/previews/src/bear.png")
    im = Image.open(p).convert("L").resize((W, H), Image.LANCZOS).filter(ImageFilter.BoxBlur(5))
    a = np.asarray(im, dtype=np.float32) / 255.0
    return np.repeat(np.repeat(a, SS, axis=0), SS, axis=1)

# ---- the ten ---------------------------------------------------------------
def fresnel(L=0):
    r1 = 62.0
    def plate(cx, cy): return ((X - cx) ** 2 + (Y - cy) ** 2) / (2 * r1 * r1)
    a = plate(CX + 60, CY - 26) + 2.5 * L
    b = plate(CX - 60, CY + 26)
    return band(a) ^ band(b)

def dazzle(L=0):
    cuts = [(0.35, -40, 30), (1.25, 60, -20), (2.05, -10, 90), (2.75, 120, 10), (0.80, -150, -60), (1.75, 200, 40)]
    code = np.zeros(X.shape, np.int64)
    for k, (a, ox, oy) in enumerate(cuts):
        s = (X - CX - ox) * np.cos(a) + (Y - CY - oy) * np.sin(a) > 0
        code |= s.astype(np.int64) << k
    h = hash2(code, code >> 3, 5)
    dirs = [(1, 0), (0, 1), (1, 1), (1, -1), (2, 1), (1, -2)]
    ph = np.zeros(X.shape, np.float32)
    d = h % 6
    for k, (a, b) in enumerate(dirs):
        n = np.hypot(a, b)
        ph = np.where(d == k, (a * X + b * Y) / n, ph)
    pitch = np.where((h >> 4) & 1, 26.0, 40.0)
    return band(ph / pitch + ((h >> 6) & 3) * 0.25 + 3.0 * L)

def tweed(L=0):
    s = 9.0
    x = X + 60 * L; y = Y + 60 * L
    i = np.floor(x / s).astype(np.int64); j = np.floor(y / s).astype(np.int64)
    over = ((i - j) % 4) < 2
    return np.where(over, (i % 8) < 4, (j % 8) < 4)

def scallop(L=0):
    R = 84.0; rs = R / 2; n = 4
    ink = np.zeros(X.shape, bool); done = np.zeros(X.shape, bool)
    k0 = np.floor((Y + R) / rs).astype(np.int64)
    for dk in range(0, 6):
        k = k0 - dk
        cy = k * rs
        off = np.where(k % 2 == 0, 0.0, R)
        cx = np.round((X - off) / (2 * R)) * (2 * R) + off
        d = np.hypot(X - cx, Y - cy)
        hit = (d <= R) & ~done
        ink = np.where(hit, band((R - d) / R * n + 0.5 + 1.5 * L), ink)
        done |= hit
    return ink

def blaze(L=0):
    dx, dy = X - CX, Y - CY
    th = np.arctan2(dy, dx) / (2 * np.pi)
    u = np.log(np.hypot(dx, dy) + 1e-3) * 1.9
    tri = np.abs(2 * np.mod(u, 1.0) - 1)
    return band(24 * th + 1.6 * tri + 2.0 * L)

def multipole(L=0):
    dx, dy = (X - CX) / 130.0, (Y - CY) / 130.0
    r2 = dx * dx + dy * dy + 1e-6
    re, im = dx / r2, -dy / r2          # 1/z
    return band(2.2 * re + 2.0 * L) ^ band(2.2 * im)

def fault(L=0):
    hs = 54.0; slip = 21.0
    k = np.floor(Y / hs).astype(np.int64)
    x = X + np.where(k % 2 == 0, slip, -slip)
    return band(np.hypot(x - CX, Y - CY) / 28.0 + 0.25 + 2.5 * L)

def flute(L=0):
    w = 64.0; mag = 3.2
    c = (np.floor(X / w) + 0.5) * w
    x = c + mag * (X - c)
    return band(np.hypot(x - W * 0.43, Y - CY) / 34.0 + 2.5 * L)

def tangle(L=0):
    c = 90.0; n = 4
    i = np.floor(X / c).astype(np.int64); j = np.floor(Y / c).astype(np.int64)
    u = X - i * c; v = Y - j * c
    o = (hash2(i, j, 11) >> 7) & 1
    u = np.where(o == 1, c - u, u)
    d = np.minimum(np.hypot(u, v), np.hypot(c - u, c - v))
    return band(n * d / c + 0.25 + 1.0 * L * 0)  # camera for this one would pick the tile turn

def kinegram(L=0):
    w = 6.0; N = 4; slide = 1.3 * w
    k = np.floor(X / w).astype(np.int64) % N
    fig = band(np.hypot(X - CX, Y - CY) / 64.0 - k / N)
    slit = np.mod((X - slide) / (N * w) + 0.8 * L, 1.0) < 1.0 / N
    return fig & slit

# ---- bench -----------------------------------------------------------------
def guilloche(L=0):
    dx, dy = X - CX, Y - CY
    r = np.hypot(dx, dy); th = np.arctan2(dy, dx)
    a = band((r + 34 * np.sin(12 * th)) / 20.0, 0.22)
    b = band((r - 34 * np.sin(12 * th)) / 20.0, 0.22)
    return a | b

CONCEPTS = [("01_fresnel", fresnel), ("02_dazzle", dazzle), ("03_tweed", tweed), ("04_scallop", scallop),
            ("05_blaze", blaze), ("06_multipole", multipole), ("07_fault", fault), ("08_flute", flute),
            ("09_tangle", tangle), ("10_kinegram", kinegram), ("bench_guilloche", guilloche)]

def sheet(tiles, cols, name, tw=640):
    th = tw * H // W; pad = 26
    rows = (len(tiles) + cols - 1) // cols
    im = Image.new("L", (cols * tw + (cols + 1) * 8, rows * (th + pad) + 8), 40)
    d = ImageDraw.Draw(im)
    for n, (label, a) in enumerate(tiles):
        x = 8 + (n % cols) * (tw + 8); y = 8 + (n // cols) * (th + pad)
        im.paste(Image.fromarray((a * 255).astype(np.uint8)).resize((tw, th), Image.LANCZOS), (x, y))
        d.text((x + 4, y + th + 6), label, fill=230)
    im.save(os.path.join(OUT, name + ".png"))

if __name__ == "__main__":
    tiles = [(n, save(n, 1 - f().astype(np.float32) if n in ("03_tweed",) else f())) for n, f in CONCEPTS]
    sheet(tiles, 2, "sheet")
    L = cam()
    cams = [("source (bear)", L.reshape(H, SS, W, SS).mean(axis=(1, 3)))]
    for n, f in [("01_fresnel", fresnel), ("07_fault", fault), ("05_blaze", blaze), ("03_tweed", tweed), ("04_scallop", scallop)]:
        a = f(L)
        if n == "03_tweed": a = 1 - a.astype(np.float32)
        cams.append((n + " + camera (K6)", save("cam_" + n, a)))
    sheet(cams, 2, "sheet_camera")
