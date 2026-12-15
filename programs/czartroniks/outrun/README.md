# Outrun

Neon perspective grid, horizon glow and banded sun; a travelling wave rolls hills through the floor.

**P12 (Terrain):** how high the hills roll. At 0% the grid floor is dead flat; raising the slider lifts rolling ridges through it, until at 100% the rows fold over into steep mountain ranges.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Scale | 0–100% | Size of the grid cells, from a fine mesh to big squares near the viewer. |
| K2 | Colour | Ink / Paper / Bauhaus / Vega / Outrun / Ultra / Ocean / Ice / Moss / Citrus / Terra / Ember / Gold / Candy / Mint / Plum | Picks one of 16 colour schemes for the ground, sky haze, grid glow and sun. Outrun (cyan grid, pink haze, amber-to-pink sun on purple) is the default. |
| K3 | Horizon | 25–75% | Height of the horizon, from a quarter to three quarters of the way up the screen; the sun sits on it. |
| K4 | Rate | -100–100 | Speed of the flight over the grid and of the rolling hills; left of centre runs it the other way, centre holds it still. From about a minute per wave to two waves a second. |
| K5 | Spread | 0–100% | Length of the hills, from a single endless swell at 0% to short, close-packed ridges at 100%. |
| K6 | Camera | 0–100% | How strongly the picture lifts and bends the grid rows and tints the sky. 0% shows the plain grid. |
| S7 | Wave | Smooth / Step | Smooth: rolling hills. Step: terraced hills, with the rows breaking along fault lines. |
| S8 | Field | Linear / Radial | Linear: ridges roll toward the viewer. Radial: diamond ripples spread from a point on the floor. |
| S9 | Space | Sky / Tunnel | Sky: the grid floor under a glowing horizon and sky. Tunnel: the floor with a mirrored grid ceiling. |
| S10 | Sun | On / Off | Shows or hides the banded sun. |
| S11 | Source | Video / Osc | Video: the input picture shapes the grid and sky. Osc: a built-in drifting diamond pattern does instead. |
| P12 | Terrain | 0–100% | Height of the rolling hills, from a dead-flat grid at 0% to steep, folding ranges at 100%. |

## Presets

Sunset Drive, Flatland, Tunnel, Ripple Pool, Terraces, Ranges.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 36 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
