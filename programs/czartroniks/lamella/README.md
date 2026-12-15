# Lamella

Picture redrawn as a wall of glossy metal tiles: lensed, rimmed, stair-stepped columns; metal palettes, brushed grain.

**P12 (Depth):** lens strength: at 0% the tiles are flat panes showing the picture, and sliding up bulges each tile into a lens that magnifies its middle and crushes the picture into a bright rim.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Columns | 3–16 | How many columns of tiles run across the screen, from 3 to 16. |
| K2 | Rows | 2–12 | How many tiles stack up each column, from 2 to 12. |
| K3 | Stair | -100–100% | Staggers each column up or down against its neighbour, up to half a tile, so the picture steps diagonally across the wall. The centre lines the columns up. |
| K4 | Lean | -100–100% | Slants the columns to the left or right, up to one column over the screen height. The centre keeps them upright. |
| K5 | Gloss | 0–200% | Strength of the bright rim highlight and the dark groove around each tile. |
| K6 | Palette | Copper / Ice / Brass / Chrome | Metal colour scheme for the tiles: Copper, Ice, Brass or Chrome. |
| S7 | Colour | Palette / Source | Palette colours the tiles in the chosen metal; Source keeps the picture's own colours. |
| S8 | Shape | Convex / Concave | Convex makes each tile a bulging lens that magnifies its middle; Concave turns the lens inside out. |
| S9 | Shuffle | Off / On | On adds a random extra stagger to each column on top of the Stair setting. |
| S10 | Brushed | Off / On | On adds a brushed-metal grain to the darker tiles. |
| S11 | Negative | Off / On | On inverts the picture's tones before they are mapped to metal. |
| P12 | Depth | 0–200% | Lens strength, from flat tiles at 0% to a hard crushed rim and zoomed centre at the top. |

## Presets

Init.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 40 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
