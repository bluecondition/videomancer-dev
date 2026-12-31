# How the putty programs are made

Copies of the working files in `.putty_work/` (not in git). Each program's `.vhd` and `.toml` are generated from one Python file, `prog/<name>.py`.

| File | What it does |
|---|---|
| `pipe.py` | compiler for the pixel path: expressions with known ranges in, VHDL with the registers placed by a linear program out |
| `cpu38.py` | the small processor of every program (512 to 1,024 words of 16 bits, 18-bit accumulator, 2 clocks an instruction): compiler for a small Python-like language, and an emulator |
| `base38.py` | what all programs share: input, sync, picture store, test sheet, output |
| `polar.py` | logarithms and angles per pixel |
| `elem.py` | several things that act on the whole picture (blasts, fingers): one of them a pixel, straight lines from block to block; a square root |
| `make.py` | `prog/<name>.py` to `programs/ron/putty/<name>/<name>.vhd` and `.toml` |
| `emu.py`, `cosim.py`, `cosim.cpp` | the processor alone: clocks and overflows; the VHDL processor against the emulator, word by word, with the room each word has before it is needed |
| `peek.py` | one field on the emulator, then the values of named variables and ports |
| `num.py` | the compiled pixel path worked out in numbers, whole pictures at once: a 1080p picture in 15 seconds, every control or every format on one sheet in a minute |
| `same.py` | one picture from the exact simulation of the chip and from the numbers, pixel by pixel (0 differences is normal; with the stored copy 1 to 2 pixels in 1,000 differ, on the lines where it is being written) |
| `probe.py` | single registers of the simulated chip against the numbers, along one line: finds where a difference begins |
| `edges.py` | the outer pixel columns and the top and bottom lines of the simulated chip's pictures against their neighbours (the output's smoothing also uses the pixels just outside the picture; numbers worked out by turns are not all there on the first lines) |
| `p38.py`, `sk.py` | pictures of a program in the fast simulator, beside its sketch; the six sketch stills on one sheet |
| `pack.sh`, `where.py`, `crit.sh`, `hs.sh` | cells of HD Analog; the same signal by signal; the slowest path, hop by hop; HD HDMI pin reading |
| `words.py`, `cfg.sh` | the processor's words, source line by source line; one configuration built the stock way |
| `notes.py`, `ship.py` | README and SUMMARY, this copy |

They expect to live in `.putty_work/tools` and `.putty_work/prog` at the repo root.

The tools grew while the programs were built, so a program's `.vhd` is what the tools of its day made of its source. Making an old one again with
these files can give different (not worse) VHDL: check and build it like a new one. The `.vhd` in the program's folder is the one that was built.
