# Bauhaus

Bauhaus shape tiles: discs, arcs, bars and triangles in a grid, re-rolled by travelling waves.

**P12 (Shuffle):** how much the travelling wave changes the tiles. At 0% the poster stays put and its figures only breathe; raising the slider lets each cell shrink, swap to a new figure and grow back as the wave passes, until at 100% the whole grid re-rolls in waves.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Scale | 0–100% | Size of the grid cells, from a fine grid of small tiles to a few big ones. |
| K2 | Shape | 0–100% | At 0% the figures fill their cells edge to edge; turning up shrinks them toward the middle with a margin of the cell colour. |
| K3 | Mix | 0–100% | Balance of curved and straight figures: all discs and arcs at 0%, all bars, triangles and squares at 100%. |
| K4 | Contrast | 0–100% | Contrast of the picture's halftone: low settings flatten it toward middle-sized figures, high settings give bold dark-to-bright shapes. |
| K5 | Colour | 1–16 | Picks one of 16 colour schemes; all four of its colours are used for cells and figures. |
| K6 | Camera | 0–100% | How many cells show the picture as a halftone of shapes, brightest areas first. 0% shows the shape poster alone. |
| S7 | Wave | Smooth / Snap | Smooth: the grid re-rolls steadily as the wave passes. Snap: it rests, then re-rolls in quick bursts. |
| S8 | Field | Linear / Radial | Linear: the wave sweeps diagonally across the grid. Radial: it ripples out from the centre. |
| S9 | Gutters | Off / On | On draws lines of the ground colour between the cells. |
| S10 | Layout | Random / Mirrored | Random: each cell picks its own figure. Mirrored: a four-way mirrored composition. |
| S11 | Source | Video / Osc | Video: the input picture drives the halftone. Osc: a built-in drifting diamond pattern does instead. |
| P12 | Shuffle | 0–100% | How much the passing wave re-rolls the tiles, from a still poster whose figures only breathe at 0% to the whole grid re-rolling in waves at 100%. |

## Presets

Poster, Mirror Quilt, Flip Board, Slot Machine, Shape Halftone, Diamond Drift, Init.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 44 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
