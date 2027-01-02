WORDRUN (programs/ron root)
v0.1.1 (2027-01-02): named settings.
  K5 Palette has 8 named settings (Natural, Vivid, Newsprint, Terminal, Amber, Blueprint, Neon, Sepia) instead of numbers; it starts on Natural as before.
  The presets, and where the knob changes, are as they were. Names show with firmware 1.1.0-rc.1 or later; older firmware shows a number.
  Settings file only: the start is the first name, so the program did not change and the eight bitstreams are v0.1.0's, repacked (compared, identical).
v0.1.0 built 2026-12-17, not flashed. Concept round 14 ("Wordrun"), approved on the round-14 page 12-17.

What it does
  The picture set in type. Along each line of text a word runs for as long as the picture keeps its colour, and
  it is a real word of exactly that many letters, in that colour. A bare wall is a column of twelve-letter
  words, a face a scatter of "a", "of", "ink".

Controls
  K1 Type (letter cells 16 .. 63 pixels wide at 1080p)  K2 Tile (the tile behind each word: letters alone at 0,
  solid tiles at 100 %)  K3 Words 5 steps (English, colour names, video terms, numbers, nonsense)
  K4 Speed (how often a word changes to another of its length; 0 = never)
  K5 Palette 8 steps (natural, vivid, newsprint, terminal, amber, blueprint, neon, sepia)  K6 Video
  S7 Case First Cap / Capitals  S8 Paper Dark / Light  S9 Lean Upright / Italic
  S10 Letters Printed / Cut Out (the letter is a hole in its tile)  S11 Video / Osc
  P12 Run: how much the colour may change before a word ends (single letters at 0, twelve-letter words at 100 %)
  Differences from the concept page: K3 has five word sets (video terms added); S9 Lean and S10 Letters are
  new; it takes 20 block RAMs, not "about four" (the word list and the glyphs are 8 each).

Engine (processing_delay_clks 28; own avid, parity-locked)
  Dashes' segmentation (TECHNIQUES "Run-length strokes from one measured line a band") with letter cells as the
  steps. A text line is the letters' height plus a gap; its first line is measured: each cell's mean colour is
  16 samples, one where the letter column changes. A cell joins the word while |dY| + (|dU| + |dV|) / 2 from
  the word's running mean stays under T = Run^2 / 4096; a word also ends at 12 letters. Last field's breaks
  (a bit a cell) move the threshold a quarter either way. Tables: per cell its word and place; per word its
  length, colour and a choice of 16.
  The choice is a hash of (text line, first cell, a slow clock + a per-word offset), so words change one at a
  time. Word list ROM 4096 x 8: four lists (English A and B, colours, video) x 8 words of each length 1 .. 12,
  addressed list & choice & (L (L - 1) / 2 + letter). Numbers and nonsense syllables are a three-add hash of
  (place, choice, word). Glyph ROM 2048 x 16: 62 glyphs (A-Z a-z 0-9) 16 x 32, one bit; the letter column and
  row step by 4096 / cell width and 8192 / letter lines, so letters scale with Type. The left margin is half
  the pixels left over after the last whole cell.
  Colour: the word's brightness x gain + offset by pixel kind (tile / letter / accent, the accent being a light
  word on a dark page or a dark one on a light page drawn the other way round), the palette a blend from the
  page colour to the colour at white; the two picture palettes keep the picture's chroma.
  Output [1 2 1] on Y, U and V, blanked outside the avid.

Sim (GHDL 720p, a Tears of Steel frame, .combo12_work/sim/wordrun_a0, defaults): real words of exactly each
  run's length in the run's colour, light runs as light tiles with dark letters, margins right. The picture
  itself reads faintly, as the concept page warned.

Block RAM 20 (HD Analog): word list 8, glyphs 8, break memory, cell table and word tables 4.

Build (stock LZX, router1, [firmware] seed = 2)
  HD Analog 92.68 MHz 5396 LC 20 | HD HDMI 90.56 5395 20 | HD Dual 93.16 5515 21 | HD Standalone 94.38 5302 20
  SD Analog 94.51 5533 21 | SD HDMI 90.11 5439 23 | SD Dual 87.94 5627 24 | SD Standalone 86.19 5431 23
  Seed 1 also passed all eight (87.1 .. 94.8 MHz) but its HD HDMI pin skew read HSYNC -1.32 ns. Seeds 2-4, one
  route each: +0.56 (data -2.83 .. -1.45) / -1.94 / -0.30. Seed 2 taken.
  dupin: no doubled inputs.

Open
  Not flashed. The picture is faint: it shows through word length, colour and tile only. Things to watch on
  hardware: a word whose brightness sits at the accent threshold may flip between the two drawings; a word's
  end hopping one cell changes the word (the break memory is there to stop it); Speed above about half may
  read as flicker.
  Other rasters: type is sized in pixels of the cell, 16 .. 63 wide at 1080p, 16 .. 43 at 720p and 16 .. 32 at
  SD, so SD only reaches the larger type (about 22 .. 45 letters across) and letters are 14 field lines tall
  at 480i at the small end.
