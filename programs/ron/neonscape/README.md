# Neonscape

Wireframe neon landscapes: grid, sun, mesh mountains, city, palms, car; gradients roll in per object.

**P12 (Horizon):** moves the horizon. Up gives more sky, down gives more ground: the number is the share of the screen above the horizon, from 25 to 75%. It moves smoothly, so you can sweep the whole scene up and down.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Land | Open / Hills / Ranges / Metro / Valley / Palms / Strip / Tunnel | Picks the landscape: Open (bare grid), Hills (a far mountain range), Ranges (far and near ranges), Metro (a city), Valley (city and near range), Palms (near range, palms, road and car), Strip (city, palms, road and car) or Tunnel (a grid tunnel with road and car). |
| K2 | Sky | Sun / Sun Clouds / Sun Birds / Dusk / Moon / Moon Clouds / Storm / Stars | Picks the sky: Sun, Sun Clouds, Sun Birds, Dusk (sun, stars, clouds and birds), Moon (with stars), Moon Clouds, Storm (moon, clouds and rain) or Stars (with birds). |
| K3 | Fill | 0–100% | Fills the wireframes with colour gradients. At 0% you see wires only; turning up rolls a gradient into one object after another, until everything is filled at 100%. The objects the scene has share the whole travel, in the order sun or moon, sky, far range or city, near range, ground (with the car), then palms and clouds. |
| K4 | Speed | -100–100 | Speed of travel; left of centre goes the other way, centre holds still. In Drive you fly forward over the grid; in Pan the layers slide sideways at different speeds. |
| K5 | Colour | Sunset / Miami / Laser / Arcade / Chrome / Toxic / Ice / Ember | Picks the colour scheme: Sunset, Miami, Laser, Arcade, Chrome, Toxic, Ice or Ember. |
| K6 | Camera | 0–100% | How strongly the picture shows: it lights up the sky, bends the grid rows and lifts the mountains and the towers. Mountains and towers rise in one piece, by how bright the picture is in that part of the screen. 0% shows the plain scene. |
| S7 | Sheen | On / Off | On sends pulses of light running along the wires; Off turns them off. |
| S8 | Shade | Smooth / Sharp | Smooth: soft colour gradients. Sharp: every gradient cut into eight hard bands. |
| S9 | View | Drive / Pan | Drive: a first-person view flying forward. Pan: travelling sideways, with parallax between the layers and a side view of the car. |
| S10 | Ground | Grid / Lake | Grid: a neon grid floor. Lake: a rippling lake that mirrors the sky. |
| S11 | Source | Video / Osc | Video: the input picture shapes the scene. Osc: a built-in drifting diamond pattern does instead. |
| P12 | Horizon | 25–75% | The share of the screen above the horizon. Up gives more sky, down more ground. |

## Presets

Init, Sunset Drive, Wire City, Storm Ranges, Mirror Lake, Tunnel Run, Beach Cruise, Chrome Poster.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 40 clocks (`processing_delay_clks`).
- Everything moves at the same speed in every video format.
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
