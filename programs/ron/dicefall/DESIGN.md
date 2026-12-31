# Dicefall — design

Ron, 2026-10-19: "how many can we get on screen at once at 10% … write a new one that has as many as possible on screen at once of different colors. It can be all D20s or a random variety of dice based on a switch. They should rotate randomly and fall like tessera." He chose numbers on the dice (fewer dice), and HD showing more than SD.

## Why NAT20's renderer can't simply draw many

NAT20 stores every die's crossing records twice, so the engine can compute the next field while this one is drawn. Its line buffer is one 256-px window. For many dice:
- the records alone would need 16+ block RAMs;
- dice anywhere across the screen would need a full-width line buffer (48+ block RAMs);
- the engine would need ~66k clocks a d20 with numerals, against 225k a field at SD.

## What Dicefall does

- **Just-in-time engine.** The engine never stops. Field after field, it computes every die in screen order (top first) into the next free entry of a 4-entry ring (192 words an entry: edges at 4e, header at 80, sprites at 8(s + 11)). Offsets 0..127 are the 512-word ring RAM; 128..191, sprites 5..12, a 256-word extension RAM (v0.2.0). So up to 13 numerals a die: every front face of a d20 (up to 10) and every corner of a d4's front faces (up to 9).
  - The renderer takes an entry when the beam reaches its die's top, and frees it once the beam has passed the bottom.
  - Only the dice near the beam are ever stored.
  - Entries carry a field tag. The renderer frees an old field's, waits on the next field's, and the engine stays one field ahead at most (skipping ahead when it falls behind).
- **No per-die state.** All dice fall at one speed (P12) with evenly staggered phases round a cycle of (screen + one die) lines. A die's place in the cycle and its generation (how many times it has wrapped) give a hash: the middle bits of the square of a 13-bit LCG.
  - The hash sets colour, kind (S7), x within the left or right half (alternating, so neighbours never overlap), and two spin angles (phase + an even rate × a tumble clock).
  - A plain LCG put consecutive dice a fixed step apart, in diagonal columns. Squaring broke that (neighbour correlation −0.49 → ≤ 0.05).
- **Two slots.** With N dice evenly staggered, never more than two share a scanline when N ≤ 2 × cycle / window. Each active die gets a 128-px slot in the line buffer.
- **Two physical line-buffer banks** (drawn / shown, swapping each line), four channels (D and F of luma, D of U8 and V8; colour steps a whole pixel at a time, which 4:2:2 hides). The renderer has the whole line.
- **Dry pre-roll.** Dice straddling the top start above line 0. At each field start the renderer runs lines −128..−1 without depositing, so their crossings and numeral texel coordinates arrive at line 0 in step. Engine-side clipping would have needed multiplies the full program ROM couldn't hold.
- **Engine changes from NAT20:**
  - a hardware divider (26 clocks; the slope and numeral-frame divides were a third of NAT20's engine time);
  - ONE register-file copy, with B read a clock after A (2 block RAMs saved, ~15% slower);
  - 1023/1024 words, 128/128 registers.
  - held from configuration until the first field start, with a watchdog that restarts it if three field starts pass without it beginning a field (v0.1.1).

## Capacity (model, `df_rtlmodel.py`)

The limit is set in `p_tid` from the format, S7 and (HD) K4's top bits, 20 at the default size and above:

| Format | Limit (d20s / mix), smallest size first |
|---|---|
| 1080p24 to 30 | 32 / 32, 28 / 28, 24 / 28 (from K4 128), 24 / 24 (256), 20 / 24 (384), 20 / 20 (512) |
| 720p50 / 60, 1080i | 24 / 28, 20 / 24 (from K4 128), 20 / 20 (256) |
| 480p, 576p | 8 / 12 |
| 480i, 576i | 4 / 6 |

They come from a timeline of the engine against the beam (the emulator's clock counts, 40 fields at full fall and tumble): the least spare time before a die is needed is 4 lines or more, except 2 to 3 with small mixed dice at 1080i. At the largest sizes 20 dice were already short: see SUMMARY.md, v1.1.0.

Measured for v0.3.0:

| Mode | Dice | Engine clocks a field (budget) | Worst line (budget) |
|---|---|---|---|
| 1080p | 20 d20s / 20 mix | 1,008k / 598k (1.24M) | 694 (2,200) |
| 720p | 20 d20s / 20 mix | 979k / 580k (1.24M) | 635 (1,650) |
| 480i | 4 d20s / 6 mix | 180k / 177k (225k) | 304 (858) |

At 10% size, HD's 20 is the two-a-scanline limit (N ≤ 2 × cycle / window), not the engine's: it has ~20% to spare (v0.2.0, every numeral drawn; v0.1 capped them at 5 a die). More dice at that size would need a third line-buffer slot (8 more block RAMs).

**SD warning:** the same picture shape, but fewer dice. At SD a field has about a fifth of HD's clocks.

## Verification (2026-10-20)

- **Engine:** GHDL register-write trace of a whole 720p field (79k writes) is identical to the microcode emulator (`df_uasm.py`).
- **Renderer:** the 720p GHDL frame equals the model (`df_rtlmodel.py`) to within 1 code below the top dice. The sim shows everything 4 lines low and the top die clipped. That is the image tester's fake 8-line vertical blank: the dry pre-roll (~12k clocks at 720p, ~20k at 1080p, ~4k at SD) overruns it, so the first lines' starts arrive mid-pre-roll. Hardware gives the pre-roll ~47k clocks at 720p, ~95k at 1080p and ~17k at SD (from two line-widths after the last active line to the next field's first).
- **Pre-roll worst case** (model, `.dicefall_work/prestats.py`, 40 fields at full fall, 11% d20s): 51k clocks at 1080p, 33k at 720p (v0.1: 44k / 31k). With the held start (v0.1.1) the 720p sim shows the picture 12 lines low, not 4 (`.dicefall_work/simdiff2.py`, fields 4, dy 12: equal to the model below row 124).

## Video mode (S9, v0.3.0)

The dice are drawn neutral over a black backdrop (VHDL overrides of the palette and ink-mask reads), so the display's luma is their light alone. The output multiplies the input by it: one shift-add product shared with colour mode's luma scaling. See SUMMARY.md.

## Block RAM

31/32: microcode 8, register file 2, engine ROM 1, die table 2, ring 4 + sprite extension 2, line buffers 8, glyphs 4.

## Build

v0.3.0: 6/6 closed at the full clock (router1; HD Dual seed 2, the rest seed 1), 72.4–82.2 MHz, 7,282–7,293 LC (95%), 31/32 EBR. Details, the timing fixes, the start-up fix, the numeral cap and video mode in SUMMARY.md.
