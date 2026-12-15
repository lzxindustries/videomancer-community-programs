# Hexbloom

Honeycomb op-art: nests of hexagon rings pump on a travelling wave; video luma blooms each cell.

**P12 (Bloom):** ring density: at 0% each cell holds a single hexagon in a frame that flips colour as the wave passes, and sliding up packs more and more rings into each cell until, at 100%, fine nests shimmer as they pump. The top always stops at the finest rings that still hold their colour.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Scale | 0–100% | Size of the honeycomb cells, from a fine comb of many small cells to a few large ones. |
| K2 | Shape | -100–100 | Shape of the rings inside each cell: six-pointed stars at the bottom, hexagons at the centre, triangles at the top. |
| K3 | Depth | 0–100% | How far the rings pump in and out as the wave passes, from barely moving to several rings deep. |
| K4 | Rate | -100–100 | Speed and direction of the travelling wave. The centre holds it still; either side runs it from a slow minute-long cycle up to two cycles a second. |
| K5 | Colour | Ink / Paper / Bauhaus / Vega / Outrun / Ultra / Ocean / Ice / Moss / Citrus / Terra / Ember / Gold / Candy / Mint / Plum | Picks one of 16 colour palettes for the ground, the two ring colours and the grout lines. |
| K6 | Camera | 0–100% | How far the input picture pushes each cell's rings, so bright cells bloom outward and dark ones stay in. At 0% only the wave moves the rings; at 100% neighbouring cells scatter strongly and flicker as the picture moves. |
| S7 | Wave | Smooth / Snap | Smooth pumps the rings in a gentle sine wave; Snap holds them at each end and flips quickly between. |
| S8 | Field | Linear / Radial | Linear sends the wave across the honeycomb in diagonal ranks; Radial ripples it outward from the centre cell. |
| S9 | Rings | Bands / Lines | Bands fills the rings with solid colour; Lines draws them as thin outlines on the ground. |
| S10 | Grout | On / Off | On draws an accent-colour grout line between the cells; Off lets the cells butt together. |
| S11 | Source | Video / Osc | Video blooms the cells from the live input; Osc uses a built-in drifting diamond pattern instead. |
| P12 | Bloom | 0–100% | Ring density, from one hexagon in a frame per cell to fine nests of many rings shimmering as they pump. |

## Presets

Honeycomb, Star Field, Flip Tiles, Wire Nests, Arrowheads, Full Bloom.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 40 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
