#!/usr/bin/env python3
"""Stamp the two VENEER builds (VHDL) from the master in this directory.

    veneer      T: Ink / Texture fill (S7), eight texture sets, no line layers
    veneer_ink  I: flat ink fill with three independent line layers (Outline, Sketch, Contour)

Only the C_* build constants differ between the VHDL copies.  Edit the master (veneer.vhd,
tables.py), never the stamped copy, then run:
    python3 tables.py && python3 variants.py
Both TOMLs (labels, defaults, presets, version, seed) are edited by hand.
"""
import os, pathlib, re, sys

HERE = pathlib.Path(__file__).resolve().parent

VARIANTS = {
    "veneer":     dict(C_VARIANT='"T"', C_HAS_OUTLINE="false", C_HAS_SKETCH="false", C_HAS_CANNY="false", C_HAS_TEX="true"),
    "veneer_ink": dict(C_VARIANT='"I"', C_HAS_OUTLINE="true", C_HAS_SKETCH="true", C_HAS_CANNY="true", C_HAS_TEX="false"),
}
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
        print("stamped", name)

if __name__ == "__main__":
    main()
