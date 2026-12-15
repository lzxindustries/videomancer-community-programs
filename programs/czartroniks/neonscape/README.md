# Neonscape

Wireframe neon landscapes: grid, sun, mesh mountains, city, palms, car; gradients roll in per object.

**P12 (Horizon):** raises and lowers the horizon, from a quarter of the way up the screen (mostly sky) to three quarters (mostly ground). It moves smoothly, so you can sweep the whole scene up and down.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Land | Open / Hills / Ranges / Metro / Valley / Palms / Strip / Tunnel | Picks the landscape: Open (bare grid), Hills (a far mountain range), Ranges (far and near ranges), Metro (a city), Valley (city and near range), Palms (near range, palms, road and car), Strip (city, palms, road and car) or Tunnel (a grid tunnel with road and car). |
| K2 | Sky | Sun / Sun Clouds / Sun Birds / Dusk / Moon / Moon Clouds / Storm / Stars | Picks the sky: Sun, Sun Clouds, Sun Birds, Dusk (sun, stars, clouds and birds), Moon (with stars), Moon Clouds, Storm (moon, clouds and rain) or Stars (with birds). |
| K3 | Fill | 0–100% | Fills the wireframes with colour gradients. At 0% you see wires only; turning up rolls a gradient into each object in turn, from the sun outward, until everything is filled at 100%. |
| K4 | Speed | -100–100 | Speed of travel; left of centre goes the other way, centre holds still. In Drive you fly forward over the grid; in Pan the layers slide sideways at different speeds. |
| K5 | Colour | Sunset / Miami / Laser / Arcade / Chrome / Toxic / Ice / Ember | Picks the colour scheme: Sunset, Miami, Laser, Arcade, Chrome, Toxic, Ice or Ember. |
| K6 | Camera | 0–100% | How strongly the picture shows: it lights up the sky, bends the grid rows and lifts the mountain ridges and rooftops. 0% shows the plain scene. |
| S7 | Sheen | On / Off | On sends pulses of light running along the wires; Off turns them off. |
| S8 | Shade | Smooth / Sharp | Smooth: soft colour gradients. Sharp: every gradient cut into eight hard bands. |
| S9 | View | Drive / Pan | Drive: a first-person view flying forward. Pan: travelling sideways, with parallax between the layers and a side view of the car. |
| S10 | Ground | Grid / Lake | Grid: a neon grid floor. Lake: a rippling lake that mirrors the sky. |
| S11 | Source | Video / Osc | Video: the input picture shapes the scene. Osc: a built-in drifting diamond pattern does instead. |
| P12 | Horizon | 25–75% | Moves the horizon from a quarter to three quarters of the way up the screen. |

## Presets

Sunset Drive, Wire City, Storm Ranges, Mirror Lake, Tunnel Run, Beach Cruise, Chrome Poster.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 36 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
