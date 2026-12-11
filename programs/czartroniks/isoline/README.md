# Isoline

Metaballs as a topographic map: tints and contour lines, islands merging through saddles. Video rises as terrain.

**P12 (Merge):** how big the islands grow. At 0% there are four small separate islands; around the middle they fuse into an archipelago; at 100% they form one continent whose contours wrap the whole group, with saddles inside.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Scale | 0–100% | Size of the path the islands travel on, from all of them piled at the centre at 0% to a wide oval across the screen. |
| K2 | Shape | 0–100% | Contour spacing: a few broad flat tints at the low end, many fine bands at the top. |
| K3 | Colour | Ink / Paper / Bauhaus / Vega / Outrun / Ultra / Ocean / Ice / Moss / Citrus / Terra / Ember / Gold / Candy / Mint / Plum | Picks one of 16 colour schemes for the sea, the tint bands and the accent. Ocean is the default. |
| K4 | Rate | -100–100 | Speed the islands travel round their path; left of centre runs them the other way, centre holds them still. From about a minute per lap to two laps a second. |
| K5 | Spread | 0–100% | How far apart the four islands are spaced along the path: at 0% they stack into one tall hill, at the top they sit in two opposite pairs. |
| K6 | Camera | 0–100% | How strongly the brightness of the picture raises the terrain and bends the coastlines. 0% shows the islands alone. |
| S7 | Wave | Smooth / Snap | Smooth: the islands glide continuously. Snap: they hop between stops on the path, resting most of the time. |
| S8 | Field | Orbit / Drift | Orbit: the islands circle an oval round the centre. Drift: they follow a figure of eight and merge as they cross in the middle. |
| S9 | Look | Tints / Lines | Tints: filled bands of colour. Lines: contour lines alone on the ground colour. |
| S10 | Index | Off / On | On draws every fourth contour, starting with the coastline, heavier in the accent colour. |
| S11 | Source | Video / Osc | Video: the input picture rises as terrain. Osc: a built-in drifting lattice of diamond terraces does instead. |
| P12 | Merge | 0–100% | Size of the islands, from four small separate islands at 0% to one continent at 100%. |

## Presets

Archipelago, Survey, Atolls, Lava Lamp, Stations, Continent.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 36 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
