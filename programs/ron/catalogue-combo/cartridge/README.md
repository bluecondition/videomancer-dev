# Cartridge

Cel shading over 8 retro palettes, Gameboy to Pico-8: ink lines, tone bands, dither, big console pixels, inking slider.

**P12 (Inking):** the pen, from a hairline to a bold brush drawing of the subject

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Edge | 0–100% | how strong an edge must be to get ink (lower = more ink) |
| K2 | Levels | Off / 10 bands / 8 bands / 6 bands / 5 bands / 4 bands / 3 bands / 2 bands | luma bands: Off / 10 / 8 / 6 / 5 / 4 / 3 / 2, spread over black..white |
| K3 | Pixels | Fine / 480 across / 240 across / 160 across | the size of the picture's pixels: full detail, or big square pixels like an old console; ink and dither sit on the same pixels |
| K4 | Palette | Gameboy / Virtual Boy / CGA / ZX Spectrum / Apple II / C64 / EGA / Pico-8 | Gameboy, Virtual Boy, CGA, ZX Spectrum, Apple II, C64, EGA, Pico-8 |
| K5 | Dither | 0–100% | 4×4 dot pattern on brightness and colour; it breaks the K2 bands into dots |
| K6 | Range | 0–400% | luma gain into the bands and palette, 0–400% (100% = unity) |
| S7 | Ink | Black / Tinted | Black / Tinted (darkest palette luma carrying the fill's hue) |
| S8 | Lines | Raw / Clean | Raw inks every edge, camera grain included; Clean smooths the tones first and draws thin even lines where two tones meet |
| S9 | Edges | Ink / Original | Ink / Original colour |
| S10 | Luma | Palette / Cel | from the palette / from the cel bands (palette hue only) |
| S11 | Invert | Off / On | luma inverted (black ↔ white) before the bands and palette |
| P12 | Inking | 0–100% | the pen in eight steps, lines 2 to 16 px wide at 1080p; a bolder pen needs a stronger edge, so the picture stays readable |

## Presets

Default, Handheld, Comic Strip, Colour Ink, Red Goggles, Fantasy.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 40 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
