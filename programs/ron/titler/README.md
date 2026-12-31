# Titler

An 80s/90s-style video character generator: two lines of 16 characters over your video, with eight classic edge/panel styles, editable live from the front panel. K5 scales the letters from a small caption to giant hero type, K6 brings up ready-made messages, and the slider runs the text across the screen like a news ticker.

**P12 (Crawl):** Bipolar news-ticker crawl: centre = stopped, up scrolls the text left, down scrolls it right, faster toward either end; it wraps around the screen. Back at the centre the text glides home to its H Position. While it moves, the Box, Half Box and Reverse panels are a bar across the whole picture and only the letters travel.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | H Position | 0–100% | Text position left to right; where the text rests when Crawl is stopped |
| K2 | V Position | 0–100% | Text position top to bottom |
| K3 | Style | Plain / Drop Shadow / Black Edge / Hollow / Emboss / Box / Half Box / Reverse | Text style: plain, shadow, edge, hollow, emboss, boxes, reverse |
| K4 | Color/Erase | White / Red / Orange / Yellow / Green / Cyan / Blue / Magenta | Edit Mode off: text colour; Edit Mode on: moves the cursor and erases every letter it passes. After editing the colour stays until you turn the knob again |
| K5 | Size/Cursor | 0–100% | Edit Mode off: text size, caption to hero; Edit Mode on: moves the edit cursor. After editing the size stays until you turn the knob again |
| K6 | Letter/Message | 0–63 | Edit Mode on: the letter written at the cursor; Edit Mode off: steps through 16 ready-made messages (this replaces the text on screen) |
| S7 | Edit Mode | Off / On | On: enables cursor and letter editing |
| S8 | Background | Video / Black | Background: live video or solid black |
| S9 | Matte | Off / On | On: letters show the video through them |
| S10 | Font | Default / Sci-Fi | Font: default blocky or Sci-Fi |
| S11 | Justify | Left / Center | Lines aligned Left or Centred |
| P12 | Crawl | -100–100% | Scrolls the text sideways like a ticker; centre stops it |

## Messages on K6

From the bottom of the knob to the top, with Edit Mode off:

BREAKING NEWS, PLEASE STAND BY, NO SIGNAL, THE END, LIVE, ON AIR, COMING UP NEXT, MORE NEWS AT 11, TO BE CONTINUED, DO NOT ADJUST YOUR SCREEN, WE INTERRUPT THIS PROGRAM, TECHNICAL DIFFICULTIES, TURN IT UP!, INSERT COIN, GOOD NIGHT!, and the greeting LZX VIDEOMANCER!

Your own text stays as long as K6 stays where it is outside Edit Mode. Loading a preset brings the message of that preset.

## Presets

Init (the power-up setting), Lower Third, News Bar, Hero Card, Video Fill, Sci-Fi Emboss, Ticker.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 8 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
