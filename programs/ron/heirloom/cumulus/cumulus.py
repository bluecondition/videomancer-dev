#!/usr/bin/env python3
# Copyright (C) 2026 czartroniks
# SPDX-License-Identifier: GPL-3.0-only
"""
CUMULUS v0.2.0 - build hook.  Writes cumulus_pkg.vhd next to this file (pure python: the builder runs it with the
system python3).

Fitted to the still WIN_20231009_00_32_55 @ 0.5 s (see .heirloom_work/rb_cumulus/notes.md):
  h      = the folded H triangle (two mirrored tiles, axis x = 521, period 939 px), hq = 0 .. 1023 per half tile
  blobs  = per line a chord |hq - c| < w; (c, w) come from the blob tape (BLOB, 512 entries over 1280 lines,
           measured row by row from the still: ellipse, tilted petals, heart, teardrop, the band's bulb)
  zones  = Psi = Yz - K t^2 (t = 1 - hq/1023) through the zone tape: cloud [50, 750), band [750, 1044),
           forest [1044, 1600), band [1600, 2098)
  colour = per zone: cloud mint / blue (shadow, ripple), band pink + white spikes / R-gradient (the green X),
           forest pink / white + dark-green spikes, a cyan comb, magenta fringes

Package contents (also read by .heirloom_work/rb_cumulus/imodel.py):
  C_CU_BLOB 512 x 24   {c(23 downto 12), w(11 downto 0)}, two's complement, hq units (1024 per half tile)
  C_CU_PAL  256 x 32   {Y, U, V, 00}: pal * 128 + (0..63 band gradient | 64 + shadow * 8 + ripple | 96 + special)
  C_CU_T2   1024 x 12  round(t^2 * 4095 / 1023^2)
  C_CU_SC   256 x 8    round(255 (1 - cos(2 pi i / 256)) / 2)
  C_CU_EXP2 256 x 16   round(32768 * 2^(i / 256))
  C_KPAL    512 x 16   the K5 Palette shared steps (v0.2.0; the pasted snippet below, post13 = True: the shell's 13/16
                       comes after), addressed by slot & the tone code cumulus.vhd gives each palette index
Colours are in the hardware convention (U register = Cr, V register = Cb); luma pre-scaled 16/13 x 0.89 for the shell's
13/16 output scale (the still's white on the 940 cap, so pink, mint and white keep their order), capped at 940.
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))

BLOB = [
    (-131, -10), (-131, 117), (-131, 230), (-131, 218), (-131, 202), (-131, 191), (-131, 178), (-131, 164),
    (-119, -7), (-105, -15), (-91, -23), (-76, -31), (-62, -39), (-48, -47), (-33, -56), (-19, -64),
    (-5, -72), (10, -80), (24, -88), (38, -96), (53, -105), (67, -113), (81, -121), (95, -129),
    (110, -137), (124, -145), (138, -154), (153, -162), (167, -170), (181, -178), (196, -186), (210, -194),
    (224, -203), (239, -211), (253, -219), (267, -227), (282, -235), (296, -243), (310, -252), (325, -260),
    (339, -268), (353, -276), (367, -284), (382, -292), (396, -301), (410, -309), (425, -317), (439, -325),
    (453, -333), (468, -342), (482, -350), (496, -358), (511, -366), (525, -374), (539, -382), (554, -391),
    (568, -399), (582, -391), (597, -382), (611, -374), (625, -366), (640, -358), (654, -350), (668, -342),
    (682, -333), (697, -325), (711, -317), (725, -309), (740, -301), (754, -292), (768, -284), (783, -276),
    (797, -268), (811, -260), (826, -252), (840, -243), (854, -235), (869, -227), (883, -219), (897, -211),
    (912, -203), (926, -194), (940, -186), (954, -178), (969, -170), (983, -162), (997, -154), (1012, -145),
    (1026, -137), (1040, -129), (1055, -121), (1069, -113), (1083, -105), (1098, -96), (1112, -88), (1126, -80),
    (1141, -72), (1155, -64), (1169, -56), (1184, -47), (1198, -39), (1212, -31), (1226, -23), (1241, -15),
    (1255, -7), (1262, 431), (1241, 500), (1217, 520), (1190, 537), (1157, 544), (1113, 530), (1024, 470),
    (1024, 491), (1024, 508), (1024, 522), (1024, 530), (1024, 539), (1024, 545), (1024, 548), (1024, 549),
    (1024, 546), (1024, 540), (1024, 528), (1024, 510), (670, 138), (639, 84), (619, 39), (599, -5),
    (590, -13), (581, -21), (572, -29), (563, -38), (554, -46), (545, -38), (535, -29), (526, -21),
    (517, -13), (508, -5), (501, 29), (495, 51), (490, 71), (483, 88), (477, 105), (471, 117),
    (464, 129), (463, 139), (457, 148), (450, 153), (443, 161), (437, 164), (430, 166), (422, 169),
    (415, 171), (410, 173), (403, 173), (396, 173), (387, 173), (381, 173), (373, 172), (367, 171),
    (361, 173), (355, 171), (348, 169), (340, 168), (333, 167), (326, 166), (319, 164), (313, 164),
    (307, 162), (302, 163), (296, 160), (288, 160), (282, 160), (276, 158), (270, 154), (264, 154),
    (259, 152), (254, 152), (247, 150), (239, 147), (234, 144), (228, 143), (223, 139), (217, 136),
    (211, 133), (205, 129), (199, 123), (193, 118), (187, 113), (182, 108), (175, 101), (168, 93),
    (164, 84), (159, 77), (153, 67), (147, 56), (141, 45), (135, 34), (129, 21), (124, -5),
    (120, -13), (116, -21), (111, -29), (107, -38), (103, -46), (98, -38), (94, -29), (90, -21),
    (85, -13), (81, -5), (77, 22), (74, 38), (0, 122), (0, 132), (0, 142), (0, 154),
    (0, 161), (0, 166), (-1, 171), (-6, 180), (-11, 186), (-16, 192), (-20, 196), (-25, 199),
    (-30, 199), (-34, 198), (-39, 197), (-44, 193), (-48, 186), (-53, 180), (-57, 172), (-62, 158),
    (-66, 145), (-71, 131), (-75, 117), (-80, 94), (-84, -7), (-88, -15), (-93, -23), (-97, -31),
    (-101, -39), (-106, -47), (-110, -42), (-114, -34), (-119, -26), (-123, -18), (-127, -10), (-132, 68),
    (-136, 153), (-140, 164), (-144, 174), (-149, 183), (-153, 190), (-157, 198), (-161, 204), (-165, 208),
    (-169, 213), (-173, 215), (-178, 217), (-182, 221), (-186, 223), (-190, 227), (-194, 229), (-198, 228),
    (-202, 229), (-206, 230), (-210, 230), (-214, 232), (-218, 234), (-222, 235), (-226, 236), (-222, 115),
    (-189, -10), (-156, -18), (-123, -26), (-90, -34), (-56, -42), (-23, -51), (10, -59), (43, -67),
    (76, -75), (109, -83), (142, -92), (175, -100), (209, -108), (242, -116), (275, -124), (308, -132),
    (341, -141), (374, -149), (407, -157), (440, -165), (473, -173), (507, -180), (540, -173), (573, -165),
    (606, -157), (639, -149), (672, -141), (705, -132), (738, -124), (772, -116), (805, -108), (838, -100),
    (871, -92), (904, -83), (937, -75), (970, -67), (1003, -59), (1037, -51), (1070, -42), (1103, -34),
    (1136, -26), (1169, -18), (1202, -10), (1235, 185), (1242, 439), (1242, 493), (1242, 544), (1242, 599),
    (1242, 655), (1242, 688), (1242, 705), (1242, 676), (1242, 651), (1242, 636), (1242, 618), (1242, 591),
    (1242, 565), (1242, 547), (1242, 511), (1242, 502), (1242, 479), (1242, 463), (1242, 454), (1242, 448),
    (1242, 443), (1242, 443), (1242, 448), (1242, 463), (1242, 485), (1242, 497), (1242, 515), (1242, 549),
    (1242, 583), (1242, 606), (1242, 626), (1242, 668), (1242, 711), (1242, 735), (1242, 761), (1242, 802),
    (1242, 842), (1242, 863), (1242, 886), (1242, 924), (1242, 938), (1242, 927), (1242, 916), (1242, 899),
    (1242, 886), (1242, 875), (1242, 866), (1242, 858), (1242, 851), (1242, 846), (1242, 844), (1242, 839),
    (1242, 838), (1242, 833), (1242, 833), (1242, 833), (1242, 838), (1242, 842), (1242, 844), (1242, 849),
    (1242, 851), (1242, 853), (1242, 860), (1242, 866), (1242, 869), (1242, 877), (1242, 881), (1242, 888),
    (1242, 899), (1242, 901), (1242, 905), (1242, 914), (1242, 921), (1242, 925), (1242, 934), (1242, 939),
    (1242, 947), (1242, 951), (1242, 955), (1242, 963), (1242, 971), (1242, 973), (1242, 982), (1242, 988),
    (1242, 992), (1242, 999), (1242, 1003), (1242, 1027), (1242, 1045), (1242, 1051), (1242, 1058), (1242, 1072),
    (1242, 1084), (1242, 1086), (1242, 1086), (1242, 1092), (1242, 1093), (1242, 1097), (1242, 1101), (1242, 1109),
    (1242, 1121), (1242, 1132), (1242, 1145), (1242, 1158), (1242, 1173), (1242, 1184), (1242, 1195), (1242, 1209),
    (1242, 1525), (1242, 1525), (1242, 1525), (1242, 1525), (1242, 1525), (1242, 1525), (1242, 1525), (1242, 1525),
    (1242, 1525), (1242, 1525), (1242, 1525), (1242, 1525), (1242, 1525), (1242, 1525), (1242, 1525), (1242, 1525),
    (1242, 1525), (1242, 1525), (1242, 1525), (1242, 1525), (1242, 1525), (1242, 1525), (1242, 1525), (1242, 1525),
    (1242, 1525), (1242, 1525), (1242, 1525), (1242, 1525), (1242, 1525), (1242, 1525), (1242, 1525), (1242, 1525),
    (1242, 1525), (1242, 1525), (1242, 1525), (1242, 1525), (-131, 1155), (-131, 1123), (-131, 1092), (-131, 1061),
    (-131, 1030), (-131, 1000), (-131, 970), (-131, 941), (-131, 912), (-131, 883), (-131, 855), (-131, 827),
    (-131, 800), (-131, 773), (-131, 747), (-131, 721), (-131, 696), (-131, 671), (-131, 647), (-131, 623),
    (-131, 599), (-131, 576), (-131, 554), (-131, 532), (-131, 511), (-131, 490), (-131, 470), (-131, 450),
    (-131, 431), (-131, 413), (-131, 395), (-131, 378), (-131, 362), (-131, 346), (-131, 331), (-131, 317),
    (-131, 304), (-131, 292), (-131, 280), (-131, 269), (-131, 260), (-131, 252), (-131, 245), (-131, 239),
    (-131, 236), (-131, 233), (-131, 223), (-131, 212), (-131, 202), (-131, 184), (-131, 164), (-131, 81),
]

# palettes: Cumulus (the still) / Orchid (the same patch's 33_43 clip: purple sky, cream clouds, yellow band)
PALS = [
    dict(bandA=(0, 247, 5), bandB=(245, 247, 5), blue=(0, 47, 255), shadow=(0, 24, 255), rip=(0, 5, 0),
         mint=(181, 238, 228), pink=(243, 197, 228), white=(240, 234, 225), magenta=(236, 89, 231),
         dkgreen=(40, 120, 30), cyan=(86, 220, 230), cwhite=(240, 234, 225), cblue=(0, 47, 255)),
    dict(bandA=(240, 110, 10), bandB=(246, 238, 3), blue=(161, 21, 254), shadow=(105, 10, 200), rip=(5, 3, 0),
         mint=(240, 238, 227), pink=(245, 196, 229), white=(240, 238, 204), magenta=(213, 78, 218),
         dkgreen=(230, 123, 16), cyan=(26, 180, 221), cwhite=(240, 238, 204), cblue=(161, 21, 254)),
]
SPECIALS = ['mint', 'pink', 'white', 'magenta', 'dkgreen', 'cyan', 'cwhite', 'cblue']


def ycc(rgb):
    r, g, b = [max(0.0, min(255.0, c)) / 255.0 for c in rgb]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    return y, (b - y) / 1.772, (r - y) / 1.402


def hw10(rgb):
    """rgb -> hardware (Y pre-scaled 16/13 x 0.89, capped 940; U = Cr, V = Cb)"""
    y, cb, cr = ycc(rgb)
    yy = 64 + y * 876
    yy = 64 + (yy - 64) * 16.0 / 13.0 * 0.89          # 0.89: the still's white (865) lands on the 940 cap
    yy = max(64, min(940, int(round(yy))))
    u = max(4, min(1020, int(round(512 + cr * 896))))
    v = max(4, min(1020, int(round(512 + cb * 896))))
    return yy, u, v


def word(t):
    y, u, v = t
    return (y << 22) | (u << 12) | (v << 2)


def pal_rgb(pal, i):
    P = PALS[pal]
    if i < 64:
        f = i / 63.0
        return tuple(P['bandA'][k] * (1 - f) + P['bandB'][k] * f for k in range(3))
    if i < 96:
        s, r = (i - 64) >> 3, (i - 64) & 7
        f = s / 3.0
        base = [P['blue'][k] * (1 - f) + P['shadow'][k] * f for k in range(3)]
        rr = (r - 3.5) / 3.5
        return tuple(base[k] + rr * P['rip'][k] * 0.5 for k in range(3))
    j = i - 96
    return P[SPECIALS[j]] if j < len(SPECIALS) else (0, 0, 0)


def pal_words():
    return [word(hw10(pal_rgb(p, i))) for p in range(2) for i in range(128)]


def blob_words():
    return [((c & 0xFFF) << 12) | (w & 0xFFF) for c, w in BLOB]


def t2_words():
    return [int(round(t * t * 4095.0 / (1023.0 * 1023.0))) for t in range(1024)]


def sc_words():
    return [int(round(255 * (1 - math.cos(2 * math.pi * i / 256.0)) / 2)) for i in range(256)]


def exp2_words():
    return [min(65535, int(round(32768 * 2 ** (i / 256.0)))) for i in range(256)]


# --- K5 Palette (Heirloom uniform controls, 2026-12) -------------------------------------------------------------
# Master copy: .heirloom_work/uniformity/palette/kpal_snippet.py.  Paste it into a program's build hook unchanged
# (the program folder stays self-contained) and emit kpal_vhdl(post13) into its package.
#
# K5 has 10 steps (2026-12-14: Ocean and Gold added as steps 9 and 10): 0 Photo, 1 the program's own second
# palette, 2..9 recolour the finished picture from eight of the Kinetic set's shared palettes
# (.kinetic_work/tools/kpalette.py).  Each palette gives two ramps sorted by luma: ground -> A -> accent and
# ground -> B -> accent; the ramp whose middle colour is the warmer (higher Cr) serves pixels whose U register
# (= Cr on the hardware) is >= 512, the other the rest, so areas that differ only in hue stay apart.
# Address = slot (3 bits) & warm (1) & band (5); slot = step mod 8 (steps 2..7 in slots 2..7, steps 8 and 9 in
# the slots 0 and 1 that Photo and the own palette never read); band = 1.25 (Y - 64) / 32, the lightest colour
# from band 27.  Word = Y / 16 (6 bits) & U / 32 (5) & V / 32 (5): neutral chroma 512 = 16 x 32 exactly.
# post13: the program scales luma 13/16 toward black after this point (store the palette's luma as is); else
# store it pre-scaled so the colours come out the same.
KPAL = [  # label, ground, A, B, accent (sRGB) -- in knob order, steps 2..9
    ("Vega",   "#0B1E5B", "#1BB5E8", "#D81E8C", "#F5D90A"),
    ("Ultra",  "#0D0221", "#7B2CBF", "#E0AAFF", "#3CF2C0"),
    ("Moss",   "#0F2A1D", "#7FB069", "#E6F0A3", "#F18F01"),
    ("Mint",   "#F7F3E9", "#2EC4B6", "#FF6B6B", "#1D3557"),
    ("Terra",  "#2B1A12", "#C8553D", "#F2D0A4", "#588B8B"),
    ("Ember",  "#1A0A00", "#FF4500", "#FFB347", "#8C1C13"),
    ("Ocean",  "#03045E", "#0096C7", "#90E0EF", "#F4F1DE"),
    ("Gold",   "#0A0A0A", "#D4A017", "#F6E7B0", "#7A5C00"),
]
KPAL_TOP = 27


def kpal_hw10(h):
    """sRGB hex -> (y, u = Cr, v = Cb) 10-bit, BT.601, Y = 64 + 876 y (the hardware convention)."""
    h = h.lstrip("#")
    r, g, b = [int(h[i:i + 2], 16) / 255.0 for i in (0, 2, 4)]
    y = 0.299 * r + 0.587 * g + 0.114 * b
    return (64 + y * 876, 512 + (r - y) / 1.402 * 896, 512 + (b - y) / 1.772 * 896)


def kpal_ramp(i, post13):
    """64 words of palette i: warm (1 bit) & band (5 bits)."""
    words = [0] * 64
    g, a, b, acc = [kpal_hw10(x) for x in KPAL[i][1:]]
    if a[1] < b[1]:
        a, b = b, a
    for warm, mid in ((1, a), (0, b)):
        st = sorted([g, mid, acc], key=lambda c: c[0])
        for band in range(32):
            t = 2.0 * min(1.0, band / float(KPAL_TOP))
            k = 0 if t < 1.0 else 1
            f = t - k
            y, cu, cv = [st[k][j] + (st[k + 1][j] - st[k][j]) * f for j in range(3)]
            if not post13:
                y = 64 + (y - 64) * 13.0 / 16.0
            qy = max(0, min(63, int(round(y / 16.0))))
            qu = max(0, min(31, int(round(cu / 32.0))))
            qv = max(0, min(31, int(round(cv / 32.0))))
            words[(warm << 5) | band] = (qy << 10) | (qu << 5) | qv
    return words


def kpal_words(post13):
    """512 words: palette i (step i + 2) in slot (i + 2) mod 8."""
    words = [0] * 512
    for i in range(len(KPAL)):
        s = (i + 2) % 8
        words[s << 6:(s + 1) << 6] = kpal_ramp(i, post13)
    return words


def kpal_vhdl(post13):
    """VHDL lines for the package: type t_kpal and constant C_KPAL (512 x 16)."""
    w = kpal_words(post13)
    lines = ['    -- K5 Palette steps 3..10 (%s): slot (step mod 8) & warm & band -> Y/16, U/32, V/32'
             % ', '.join(p[0] for p in KPAL),
             '    type t_kpal is array (0 to 511) of std_logic_vector(15 downto 0);',
             '    constant C_KPAL : t_kpal := (']
    for r in range(0, 512, 12):
        row = ', '.join('x"%04X"' % v for v in w[r:r + 12])
        lines.append('        ' + row + (',' if r + 12 < 512 else ''))
    lines.append('    );')
    return lines
# --- end K5 Palette ------------------------------------------------------------------------------------------------

def vhd_array(name, words, width, typ):
    lines = ['    type %s is array (0 to %d) of std_logic_vector(%d downto 0);' % (typ, len(words) - 1, width - 1),
             '    constant %s : %s := (' % (name, typ)]
    hexw = (width + 3) // 4
    body = []
    for k in range(0, len(words), 8):
        chunk = words[k:k + 8]
        if width % 4 == 0:
            body.append('        ' + ', '.join('x"%0*X"' % (hexw, w) for w in chunk))
        else:
            body.append('        ' + ', '.join('"%s"' % format(w, '0%db' % width) for w in chunk))
    lines.append(',\n'.join(body))
    lines.append('    );')
    return '\n'.join(lines)


def main():
    parts = ['-- Generated by cumulus.py - do not edit.',
             'library ieee;', 'use ieee.std_logic_1164.all;', '',
             'package cumulus_pkg is',
             vhd_array('C_CU_BLOB', blob_words(), 24, 't_cu_blob'),
             vhd_array('C_CU_PAL', pal_words(), 32, 't_cu_pal'),
             vhd_array('C_CU_T2', t2_words(), 12, 't_cu_t2'),
             vhd_array('C_CU_SC', sc_words(), 8, 't_cu_sc'),
             vhd_array('C_CU_EXP2', exp2_words(), 16, 't_cu_exp2'),
             '\n'.join(kpal_vhdl(True)),
             'end package cumulus_pkg;', '']
    with open(os.path.join(HERE, 'cumulus_pkg.vhd'), 'w') as f:
        f.write('\n'.join(parts))


if __name__ == '__main__':
    main()
