# CGA Diag 2 (cga_diag2) — per-block temporal Hold

Diagnostic copy 2 of CGA v2.0.9, made from cga_diag on 2026-12-04 after Ron saw cga_diag on hardware: "still seeing a significant amount of flickering pixels with S7 and S11 in all combinations". It loads beside CGA and CGA Diag (program_id `com.czartroniks.cga_diag2`, name "CGA Diag 2", version 2.0.9). The flashable file is `out/rev_b/ron/cga_diag2.vmprog`.

## What changed

- **S7 Stability is gone**: its shared 16x16 tiles and two ping-pong grids (16 block RAMs) are removed.
- **S7 Hold** replaces it. Every block keeps one bit of its own: a code for the colour it showed last field, which is the low bit of the colour's luma rank. Adjacent luma zones alternate, so the two colours that compete at a border always have different codes.
  - If the best colour's code differs from the stored bit, and the nearest colour that carries the stored code is within the margin, that colour is shown instead. The block keeps its colour.
  - The code of whatever is shown is written back.
  - **Luma decisions:** the competing colour is the neighbouring zone across the nearer border, kept while the luma (contrast-scaled, dither included) is within ML codes of that border.
  - **Nearest decisions:** the competing colour is the nearer of the two palette entries with the stored code, kept while it is within MN units of the 5-bit distance.
  - Nothing is shared between blocks. The Bayer offset is part of each block's own value, so dither patterns stay intact.
- **S9 Hold Amt** (was Scanlines; Scanlines is now tied Off):
  - Low = ML 12, MN 2.
  - High = ML 30, MN 5.
  - At the default Contrast 836 the luma gain is 1.625x, so ML 12 / 30 equals about 7.4 / 18.5 codes of input luma. At Contrast 50% it is 12 / 30 input codes.
- **S11 Smooth** is unchanged from cga_diag (Snow stays tied Off).
- **S7 Off + S11 Off** gives cga v2.0.9 bit for bit, with Stability, Scanlines and Snow off. Latency is 7 (+1 pad) in every combination.
- **Defaults:** S7 On, S9 Low, S11 On.
- **Presets:** all five get S7 On, S9 Low, S11 On. "Smooth Test" is renamed "Hold Test": S7 On, S9 Low, S11 Off (the Hold alone).

### The store

- 69,632 bits in 17 block RAMs: one 32768x2 memory (16 EBR) plus one 2048x2 (1 EBR).
- **Addressing:**
  - Block b = row base + column. The row base goes up by the blocks per line at each row wrap: 1920 / H virtual units at 1080 and 720, 1440 / H at SD. There is no multiply.
  - Rows are counted from the vsync edge and never use field_n, so a block has the same address in every field, interlaced fields included.
- **Bit layout:**
  - b < 65,536 → RAM A, word b(14:0), bit b(15).
  - b < 69,632 → RAM B, word b(10:0), bit b(11).
  - The two blocks sharing a word are 32,768 (A) or 2,048 (B) blocks apart, so the read-modify-write never meets its partner.
- **Timing:** each word is read once per block, on the block's decision pulse (read enable), and written about 9 clocks later. A read never addresses the word written in the same clock, so `no_rw_check` is valid. yosys emulate_transparency is down from 2 to 1; the remaining one is the column buffer, as before.
- **Capacity:**
  - A field that addresses a block past 69,632 turns Hold off for the next field.
  - A column past the line's nominal count (a long analog line) only goes un-held.
- **Boot and control changes:**
  - Hold waits until the third field end after power-up. The plain fields before that write the bits, so neither an all-zero nor a random power-up store reaches the screen.
  - A control change clears nothing and does not pause Hold. After a K2/K3 change the bits belong to other blocks for one field; that field can show the runner-up wherever it is within the margin, and the bits are re-learnt by the next field.

### Where Hold is active (rows x blocks per line ≤ 69,632)

| H Size | 1080p / 720p: V sizes with Hold | SD: V sizes with Hold |
|---|---|---|
| 2x (960 / 720 per line) | 16x only | 16x only |
| 4x (480 / 360) | 8x, 16x | 8x, 16x |
| CGA, 4-colour (320 / 240) | CGA, 8x, 16x | 4x, CGA, 8x, 16x |
| CGA in Mono 640 / Composite (640 dots / 480) | 16x only | 8x, 16x |
| 8x (240 / 180) | 4x, CGA, 8x, 16x | 4x, CGA, 8x, 16x |
| 16x (120 / 90) | all | all |

Rows are 1080 / V: 540, 270, 216, 135 and 68. The TOML default (8x / 8x) is held.

**The Composite and Green Mono presets (Mono 640 / Composite at H CGA, V CGA) run un-held at HD.**

The 640-dot modes are held per dot wherever they fit; no sharing rule is used. In the model, one bit per 2-dot pair gave only ×1.3–1.6, against ×3 for a bit per dot (`pairshare.log`), and it judges a dot against its neighbour's dither phase, which is the tile problem in small.

## Diagnosis (the model, before the build)

### (a) Heavier and correlated noise

Flicker is the % of blocks changing per frame pair, original → Smooth. Each figure is the mean of bear + selfie and of dither 0 / 679 (`diag_table.txt`).

| noise | mode | CGA | 8x | 16x |
|---|---|---|---|---|
| white s6 | Luma | 7.04 → 3.03 (x2.3) | 5.15 → 1.57 (x3.3) | 3.95 → 0.84 (x4.7) |
| white s6 | Nearest | 11.61 → 3.47 (x3.3) | 7.91 → 1.94 (x4.1) | 5.21 → 1.11 (x4.7) |
| white s6 | Composite | 2.78 → 0.99 | 1.44 → 0.41 | 1.13 → 0.22 |
| white s10 | Luma | 11.54 → 4.98 (x2.3) | 8.54 → 2.63 (x3.2) | 6.41 → 1.40 (x4.6) |
| white s10 | Nearest | 19.50 → 6.22 (x3.1) | 14.06 → 3.26 (x4.3) | 9.69 → 1.73 (x5.6) |
| line s2 + white s2 | Luma | 5.37 → 2.23 | 5.13 → 1.59 | 5.28 → 1.16 |
| line s2 + white s2 | Nearest | 8.40 → 2.77 | 7.75 → 1.97 | 7.89 → 1.57 |
| line s4 + white s2 | Luma | 9.52 → 4.00 (x2.4) | 9.62 → 2.97 (x3.2) | 9.82 → 2.16 (x4.5) |
| line s4 + white s2 | Nearest | 16.18 → 5.38 (x3.0) | 15.58 → 3.72 (x4.2) | 15.74 → 2.85 (x5.5) |
| low-pass s6 (8-px box) | Luma | 4.64 → 1.99 | 4.27 → 1.32 | 3.56 → 0.77 |
| low-pass s6 (8-px box) | Nearest | 6.98 → 2.41 | 6.16 → 1.62 | 4.57 → 1.00 |

- Smooth keeps its ×2.3–5.6 under every noise kind, but the residue scales with the noise. At s10, or with a per-line offset of s4, 4–6% of blocks still flip every field at CGA size.
- Line-correlated noise does not shrink with block size in the original (9.5% at every size), because a whole block row moves together. Smooth's vertical pole does reduce it.

### (b) 1080i source, no noise at all

This is the % of blocks that differ between field A and field B, original → Smooth.

| picture | mode | CGA | 8x | 16x |
|---|---|---|---|---|
| bear | Luma | 7.86 → 7.86 | 6.20 → 2.31 | 5.13 → 1.38 |
| bear | Nearest | 3.48 → 3.48 | 2.95 → 1.29 | 2.59 → 0.85 |
| selfie | Luma | 22.09 → 22.09 | 18.88 → 7.08 | 16.08 → 4.01 |
| selfie | Nearest | 11.61 → 11.61 | 9.92 → 3.88 | 8.11 → 2.11 |
| selfie | Composite | 10.20 → 10.20 | 7.37 → 2.52 | 6.08 → 1.34 |

- **Why it happens:** on hardware field_n is tied high, so both fields start their rows at the same place. Each field samples its own set of source lines (even, then odd), so a block's first-line sample alternates between two different lines. That is a 30 Hz flicker on every horizontal edge and in fine texture, with no noise at all.
- **What k Smooth uses on a 1080i field** (from the VHDL: ys = 512, 2 virtual units per field line; h = V / 2 field lines):

  | V Size | Field lines per row | k | Smooth |
  |---|---|---|---|
  | 2x | 1 | 0 | passes through (original path) |
  | 4x | 2 | 0 | passes through |
  | CGA | 2.5 | 0 | passes through |
  | 8x | 4 | 2 | active |
  | 16x | 8 | 3 | active |

  At SD, Smooth is bypassed nearly everywhere. At 480i a CGA row is 1.1 field lines and 8x is 1.8 (k 0), 16x is 3.6 (k 1). At 576i, 16x gets k 2.
- **Most likely cause of Ron's result:** if his source is a computer or player on 1080i60 (no 1080p60 timing exists), this alone gives 8–22% of blocks flickering at the default-ish CGA size. Neither S7 nor S11 touches it at V ≤ CGA.
- **Smooth with k 1 instead of 0 on 2.5-line rows** (not built; S11 is unchanged by spec; `fields_k1.log`), 1080i CGA, clean:
  - Luma flicker: bear 8.0 → 4.6, selfie 23.9 → 14.6.
  - With Hold High: bear 0.23, selfie 2.9.
  - With k 2: bear 2.7 / 0.01, selfie 9.5 / 0.5.

## The Hold in the model

Run over 8 frames; flicker is the mean per-frame % over frames 3..8, mean of bear + selfie. Full table in `table2.txt` (both dithers, reductions).

### Luma decisions, Dither 679 (TOML default)

| noise | size | orig | Smooth | Hold Low | Hold High | Sm + Hold Low | Sm + Hold High |
|---|---|---:|---:|---:|---:|---:|---:|
| white s3 | CGA | 3.39 | 1.33 | 0.60 | 0.04 | 0.02 | 0.00 |
| white s3 | 8x | 2.35 | 0.68 | 0.21 | 0.00 | 0.00 | 0.00 |
| white s3 | 16x | 1.82 | 0.35 | 0.06 | 0.00 | 0.00 | 0.00 |
| white s6 | CGA | 6.67 | 2.63 | 3.03 | 0.71 | 0.28 | 0.01 |
| white s6 | 8x | 4.73 | 1.36 | 1.44 | 0.20 | 0.02 | 0.00 |
| white s6 | 16x | 3.58 | 0.71 | 0.61 | 0.04 | 0.01 | 0.00 |
| white s10 | CGA | 11.10 | 4.40 | 7.07 | 3.08 | 1.16 | 0.14 |
| white s10 | 8x | 7.83 | 2.26 | 4.04 | 1.16 | 0.15 | 0.01 |
| white s10 | 16x | 5.81 | 1.20 | 2.25 | 0.36 | 0.05 | 0.01 |
| line s4 + white s2 | CGA | 9.12 | 3.59 | 5.21 | 1.84 | 0.68 | 0.05 |
| line s4 + white s2 | 8x | 8.96 | 2.62 | 5.01 | 1.75 | 0.25 | 0.01 |
| line s4 + white s2 | 16x | 9.45 | 1.93 | 5.29 | 1.78 | 0.11 | 0.03 |
| 1080i fields, clean | CGA | 13.99 | 13.99 | 9.21 | 5.77 | 9.21 | 5.77 |
| 1080i fields, clean | 8x | 11.58 | 4.25 | 7.07 | 4.08 | 1.01 | 0.16 |
| 1080i fields, clean | 16x | 9.79 | 2.54 | 5.39 | 2.86 | 0.20 | 0.06 |

### Nearest decisions, Dither 0

| noise | size | orig | Smooth | Hold Low | Hold High | Sm + Hold Low | Sm + Hold High |
|---|---|---:|---:|---:|---:|---:|---:|
| white s3 | CGA | 5.27 | 1.92 | 1.57 | 1.37 | 0.43 | 0.41 |
| white s3 | 8x | 3.56 | 1.12 | 0.93 | 0.85 | 0.28 | 0.27 |
| white s3 | 16x | 2.46 | 0.56 | 0.59 | 0.56 | 0.20 | 0.19 |
| white s6 | CGA | 11.93 | 3.73 | 5.80 | 4.63 | 0.92 | 0.83 |
| white s6 | 8x | 8.22 | 2.06 | 3.13 | 2.63 | 0.53 | 0.50 |
| white s10 | CGA | 19.67 | 6.64 | 12.62 | 10.24 | 2.16 | 1.84 |
| line s4 + white s2 | CGA | 16.29 | 5.89 | 9.47 | 7.59 | 1.80 | 1.54 |
| 1080i fields, clean | CGA | 8.18 | 8.18 | 3.26 | 2.68 | 3.26 | 2.68 |
| 1080i fields, clean | 8x | 7.04 | 2.77 | 2.58 | 2.11 | 0.64 | 0.62 |

**Margins, calibrated at white s3 with no Smooth** (geo-mean over sizes and pictures):
- **Luma:** ML 12 gives ×12.3 (dither 0) / ×12.8 (679), which is the "about 10x" Low. ML 30 (2.5x) gives ×580–690.
- **Nearest:** MN 2 gives only ×4.9 / ×3.0, and MN 5 gives ×5.2 / ×3.2: it saturates. One bit cannot reach 10x in Nearest. The flips that remain are between colours with the SAME code (black ↔ light cyan, light magenta ↔ white in Cyn/Mag), which the luma-rank bit cannot tell apart. The luma-rank partition was still the best of the three possible pairings (`pairs.py`).
- **Smooth + Hold** multiply: ×130–2300 in Luma at s6, ×12–20 in Nearest. Every noise kind ends at or below about 1.2% at 8x and 16x, and about 2.4% at CGA (1080i aside).
- **1080i at CGA** is the exception. Smooth does nothing there (k 0), and Hold only catches the alternation where the two source lines sit within the margin of each other: Luma 14 → 9.2 (Low) / 5.8 (High).

### Price

- **Clean still:** nothing changes, because the stored code is the best colour's code. The renders are identical to the original and the stills show no detail loss.
- **White s3:** the share of blocks showing the runner-up (shown ≠ this frame's best) is:
  - Luma: Hold Low 1.7–2.6%, Hold High 1.9–3.7%.
  - Nearest: Hold Low 1.6–3.4%, Hold High 1.7–3.9%.
  - With Smooth: 0.3–1.7%.
- **These blocks are not wrong more often.** The share of blocks differing from the clean still's plain answer goes DOWN with Hold Low. At CGA Luma d679: original 2.38%, Hold Low 1.43%, Hold High 2.20%, Smooth + Hold Low 0.85%.
- **Edge lag:** a block keeps its colour until its value is past the border by the margin: ML 12 / 30 codes ≈ 7 / 18 codes of input luma at the default contrast.
  - On a slow pan (1 px per field, clean), 2.8–3.5% (Low) / 5.6–7.6% (High) of blocks lag one or more fields in Luma; Nearest is 2.4–4.3% / 3.1–6.0%.
  - On a fade of 1 code per field, the lag is about 7 / 18 fields.
- **Cold store (model of what the boot wait prevents)** — first held field, white s3:
  - All-zero store: 3.5–4.4% (Low) / 9–10% (High) of blocks show the runner-up.
  - Random store: up to 8.7% / 13.9% in Nearest.
  - Plain-seeded store (what the RTL does): 1.6–4.1%, the same as steady state.

### Stills

In `.inkdiag_work/cga/v2/stills/`: `hold_bear_CGA_cm_luma_d679.png`, `hold_bear_CGA_cm_near_d0.png`, `hold_bear_8x_cm_luma_d679.png`, `hold_bear_8x_cm_near_d0.png`. Each sheet shows original / Hold Low / Hold High / Smooth + Hold Low at white s3, frame 8 (half resolution), and below them the blocks that changed from frame 7 to 8 in red.

## RTL checks

- **GHDL synthesis-elaboration:** clean. The TOML passes `toml_to_config_binary.py`.
- **Two RTL sims at 1080p29.97, decimation 1** (`sim/multisim.py`, `sim/compare2.py`, `sim/compare2.log`).
  - The SDK tester cannot feed several frames or noise between them, so a wrapper patches its stimulus builder and testbench capture target in-process; the SDK files are not edited.
  - Input: bear with a DIFFERENT white s6 noise field in each of 7 frames; 6 frames captured.
  - Settings: Cyn/Mag, H CGA, V CGA (320 x 216 = 69,120 blocks, so both store RAMs and both word bits are used), Contrast 836, Color 1023, Ink Black, S8 High, S9 Low, S10 Luma, Dither 679.
  - **Hold On + Smooth On:** 0 mismatches out of 69,120 blocks in every captured frame against the integer model with the RTL's boot timing (frames 1–2 plain, held from frame 3). The model holds 1.7–1.8% of blocks in those frames, so the comparison does discriminate. Flicker on this sim falls from 2.2% (Smooth alone, frames 1–2) to 0.39 / 0.31 / 0.27 / 0.23% over held frames 3..6.
  - **Hold Off + Smooth Off:** 0 mismatches in all 6 frames against the model's original path (flicker 5.8–6.0% per frame). That is cga v2.0.9 with Stability off, bit for bit, and the same model was matched to the original in the cga_diag sims.
  - Sim scratch (stimulus, output, GHDL build, input frames) is deleted; the last-frame PNGs are in `sim/hold/` and `sim/plain/`.

## Build

`./build_programs.sh ron cga_diag2`, router2. Every config passed on seed 1 (no retries).

| config | seed | Fmax (post-route) | LC | EBR |
|---|---|---|---|---|
| HD Analog | 1 | 83.68 MHz | 5819 / 7680 | 25 / 32 |
| SD Analog | 1 | 87.59 MHz | 5839 | 25 |
| HD HDMI | 1 | 83.93 MHz | 5836 | 25 |
| SD HDMI | 1 | 81.49 MHz | 5827 | 25 |
| HD Dual | 1 | 80.65 MHz | 5823 | 25 |
| SD Dual | 1 | 81.26 MHz | 5817 | 25 |

- EBR is 25 = 2 column buffer + 6 Smooth + 17 Hold, under the budget of 26.
- Standalone yosys LUTs: cga 2802, cga_diag 3163, cga_diag2 2916.
- iceunpack passed on all six. `out/rev_b/ron/cga_diag2.vmprog`, 389,010 bytes.

## Switches

- **S7:** was Stability, which is removed entirely. Now Hold Off / On, default On.
- **S9:** was Scanlines, now tied Off. Now Hold Amt Low / High, default Low.
- **S10:** Color Mode, unchanged.
- **S11:** Smooth, as in cga_diag (was Snow, tied Off).

## Hardware uncertainties

- **The source.**
  - At 1080i, CGA size, the field alternation stays at 6–9% even with Hold High. 8x or 16x with Smooth + Hold is the clean case.
  - At SD, Smooth is bypassed at most sizes, so Hold does the work alone.
  - Ron's source, timing and knob positions are still unknown.
- **Nearest mode** gains only ×3–5 from Hold alone. If Ron runs Nearest, Smooth + Hold is the combination to judge.
- **The hold store maps to 16 + 1 EBR** with a yosys-built 16:1 read mux and read enable. Sims cannot see block-RAM mapping faults. A mapping fault would show as blocks sticking at a neighbour colour.
- **Composite and Green Mono presets** run un-held at H/V CGA, by capacity. Hold engages there only at V 16x.
- **Pot noise on Contrast or Color** now never pauses Hold (there is no re-seed). The margin is in contrast-scaled luma, so slow contrast moves lag by up to the margin.
