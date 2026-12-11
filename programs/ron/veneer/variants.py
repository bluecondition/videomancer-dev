#!/usr/bin/env python3
"""Stamp the two VENEER builds (VHDL + TOML) from the master in this directory.

    veneer      T: Ink / Texture fill (S7), eight texture sets, no line layers
    veneer_ink  I: flat ink fill with three independent line layers (Outline, Sketch, Contour)

Only the C_* build constants differ between the VHDL copies; both TOMLs are generated here.
Edit the master (veneer.vhd, tables.py, this file), never the stamped copy, then run:
    python3 tables.py && python3 variants.py
"""
import os, pathlib, re, sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import tables

VARIANTS = {
    "veneer":     dict(C_VARIANT='"T"', C_HAS_OUTLINE="false", C_HAS_SKETCH="false", C_HAS_CANNY="false", C_HAS_TEX="true"),
    "veneer_ink": dict(C_VARIANT='"I"', C_HAS_OUTLINE="true", C_HAS_SKETCH="true", C_HAS_CANNY="true", C_HAS_TEX="false"),
}
VERSION = "0.1.0"
SETS = tables.SET_NAMES
LEV = {2: 73, 3: 219, 4: 365, 5: 512, 6: 658, 7: 804, 8: 950}          # P12 zone centres
Z8 = lambda i: 64 + 128 * i                                             # 8-zone knob centres
Z4 = lambda i: 128 + 256 * i

def stepped(pid, name, labels, default):
    return (f'[[parameter]]\nparameter_id = "{pid}"\nname_label = "{name}"\n'
            f'value_labels = [{", ".join(chr(34) + l + chr(34) for l in labels)}]\ninitial_value_label = "{default}"\n')

def linear(pid, name, initial, lo=0, hi=100, suffix="%"):
    return (f'[[parameter]]\nparameter_id = "{pid}"\nname_label = "{name}"\ncontrol_mode = "linear"\n'
            f'display_min_value = {lo}\ndisplay_max_value = {hi}\ninitial_value = {initial}\ndisplay_float_digits = 0\n'
            f'suffix_label = "{suffix}"\n')

def preset(name, k, s, p12):
    assert len(name) <= 15, name
    lines = [f'[[preset]]\nname = "{name}"']
    lines += [f'rotary_potentiometer_{i + 1} = {v}' for i, v in enumerate(k)]
    lines += [f'toggle_switch_{i + 7} = {v}' for i, v in enumerate(s)]
    lines.append(f'linear_potentiometer_12 = {p12}\n')
    return "\n".join(lines)

def header(pid, name, cats, desc, note):
    assert len(desc.encode()) <= 127, len(desc.encode())
    return (f'{note}\n\n[program]\nprocessing_delay_clks = 84\nprogram_id = "com.czartroniks.{pid}"\n'
            f'program_name = "{name}"\nprogram_version = "{VERSION}"\nabi_version = ">=1.0,<2.0"\nauthor = "czartroniks"\n'
            f'license = "GPL-3.0"\ncategories = [{", ".join(chr(34) + c + chr(34) for c in cats)}]\nprogram_type = "processing"\n'
            f'description = "{desc}"\nhardware_compatibility = ["rev_b"]\ncore = "yuv444_30b"\n')

def toml_veneer():
    P = [
        stepped("rotary_potentiometer_1", "Texture", SETS, "Timber"),
        linear("rotary_potentiometer_2", "Hue", 0, 0, 360, "deg"),
        linear("rotary_potentiometer_3", "Depth", 768),
        stepped("rotary_potentiometer_4", "Colour", ["Source", "Tint", "Palette", "Patchwork"], "Palette"),
        linear("rotary_potentiometer_5", "Drift", 64),
        stepped("rotary_potentiometer_6", "Relief", ["Flat", "Soft", "Embossed", "Deep"], "Embossed"),
        stepped("toggle_switch_7", "Fill", ["Ink", "Texture"], "Texture"),
        stepped("toggle_switch_8", "Thresholds", ["Fixed", "Adaptive"], "Adaptive"),
        stepped("toggle_switch_9", "Invert", ["Normal", "Invert"], "Normal"),
        stepped("toggle_switch_10", "Light", ["Left", "Right"], "Left"),
        stepped("toggle_switch_11", "Detail", ["Normal", "Dense"], "Normal"),
        linear("linear_potentiometer_12", "Levels", LEV[5], 2, 8, ""),
    ]
    #                          K1       K2   K3    K4     K5   K6        S7 S8 S9 S10 S11  P12
    PR = [
        preset("Timber",       [Z8(1),   0, 768, Z4(2),  64, Z4(2)], [1, 1, 0, 0, 0], LEV[5]),
        preset("Stone Source", [Z8(0),   0, 700, Z4(0),   0, Z4(2)], [1, 1, 0, 0, 0], LEV[5]),
        preset("Tide Drift",   [Z8(2),   0, 832, Z4(2), 200, Z4(1)], [1, 1, 0, 0, 0], LEV[4]),
        preset("Moss Patch",   [Z8(3),   0, 768, Z4(3),  64, Z4(2)], [1, 1, 0, 1, 0], LEV[6]),
        preset("Hide",         [Z8(4),   0, 900, Z4(2),   0, Z4(1)], [1, 1, 0, 0, 0], LEV[4]),
        preset("Ember Deep",   [Z8(5),   0, 960, Z4(2), 130, Z4(3)], [1, 1, 0, 0, 1], LEV[5]),
        preset("Orchid Tint",  [Z8(6), 512, 832, Z4(1),  64, Z4(2)], [1, 1, 1, 0, 0], LEV[6]),
        preset("Paper Wash",   [Z8(7),   0, 960, Z4(0),   0, Z4(0)], [0, 1, 0, 0, 0], LEV[4]),
    ]
    note = ("# VENEER -- flat matte regions filled with ink colour or generative organic textures.\n"
            "# See veneer.vhd.\n"
            "# Sibling build: veneer_ink (line layers instead of textures).")
    return header("veneer", "Veneer", ["Organic", "Material", "Render", "Craft"],
                  "Re-renders video as flat regions filled with generative organic textures (stone, timber, tide, hide) or ink colour.",
                  note) + "\n" + "\n".join(P) + "\n# Presets are hand-written starting points; capture real ones with ./capture_preset.sh.\n\n" + "\n".join(PR)

def toml_ink():
    P = [
        stepped("rotary_potentiometer_1", "Palette", SETS, "Stone"),
        linear("rotary_potentiometer_2", "Hue", 0, 0, 360, "deg"),
        linear("rotary_potentiometer_3", "Sketch", 0),
        stepped("rotary_potentiometer_4", "Colour", ["Source", "Tint", "Palette", "Patchwork"], "Source"),
        linear("rotary_potentiometer_5", "Contour", 512),
        stepped("rotary_potentiometer_6", "Outline", ["Off", "Thin", "Medium", "Bold"], "Off"),
        stepped("toggle_switch_7", "Ground", ["Black", "Colour"], "Black"),
        stepped("toggle_switch_8", "Thresholds", ["Fixed", "Adaptive"], "Adaptive"),
        stepped("toggle_switch_9", "Ink", ["Black", "White"], "Black"),
        stepped("toggle_switch_10", "Strokes", ["Dark Side", "Both"], "Dark Side"),
        stepped("toggle_switch_11", "Paper", ["Colour", "Blank"], "Colour"),
        linear("linear_potentiometer_12", "Levels", LEV[4], 2, 8, ""),
    ]
    #                           K1     K2   K3    K4     K5   K6        S7 S8 S9 S10 S11  P12
    PR = [
        preset("Flat Mattes",  [Z8(0), 0,   0, Z4(0),   0, Z4(0)], [0, 1, 0, 0, 0], LEV[4]),
        preset("Sketch",       [Z8(0), 0, 200, Z4(0),   0, Z4(0)], [0, 1, 0, 0, 0], LEV[4]),
        preset("Contour",      [Z8(0), 0,   0, Z4(0), 512, Z4(0)], [0, 1, 0, 0, 0], LEV[4]),
        preset("Contour Bold", [Z8(0), 0,   0, Z4(0), 900, Z4(0)], [0, 1, 0, 0, 0], LEV[4]),
        preset("Outline",      [Z8(0), 0,   0, Z4(0),   0, Z4(2)], [0, 1, 0, 0, 0], LEV[4]),
        preset("All Lines",    [Z8(0), 0, 512, Z4(0), 512, Z4(1)], [1, 1, 0, 0, 0], LEV[5]),
        preset("Blank Paper",  [Z8(0), 0, 700, Z4(0), 700, Z4(0)], [0, 1, 0, 1, 1], LEV[4]),
        preset("Palette Ink",  [Z8(5), 0,   0, Z4(2), 512, Z4(0)], [1, 1, 1, 0, 0], LEV[5]),
    ]
    note = ("# VENEER INK -- flat ink mattes with three line layers (outline, sketch, contour).\n"
            "# The VHDL beside it is a stamped copy of veneer.vhd (only its build constants differ).")
    return header("veneer_ink", "Veneer Ink", ["Edges", "Print", "Render", "Craft"],
                  "Re-renders video as flat ink mattes with three line layers: region outline, sketch strokes and thin contours.",
                  note) + "\n" + "\n".join(P) + "\n# Presets are hand-written starting points; capture real ones with ./capture_preset.sh.\n\n" + "\n".join(PR)

def write_if_changed(path, text):
    if path.exists() and path.read_text() == text: return
    tmp = path.with_suffix(path.suffix + ".tmp"); tmp.write_text(text); os.replace(tmp, path)

def stamp_vhd(src, name, cfg):
    out = src
    for k, v in cfg.items():
        pat = re.compile(r"^(\s*constant\s+%s\s*:\s*\w+\s*:=\s*)[^;]+;" % k, re.M)
        out, n = pat.subn(lambda m: m.group(1) + v + ";", out)
        if n != 1: sys.exit(f"{name}: constant {k} matched {n} times")
    if name != "veneer":
        out = out.replace("-- VENEER -- re-renders video",
                          f"-- {name.upper()} -- STAMPED COPY of veneer.vhd (the VENEER program); only the\n-- BUILD CONFIGURATION constants differ.\n-- VENEER -- re-renders video", 1)
    return out

def main():
    vhd = (HERE / "veneer.vhd").read_text()
    for name, cfg in VARIANTS.items():
        d = HERE.parent / name; d.mkdir(exist_ok=True)
        write_if_changed(d / f"{name}.vhd", stamp_vhd(vhd, name, cfg))
        write_if_changed(d / f"{name}.toml", toml_veneer() if name == "veneer" else toml_ink())
        print("stamped", name)

if __name__ == "__main__":
    main()
