# Cellcam

Live pixelation zoom: cells outlined by the luma steps around them (or raw edges), with held, live or smeared chroma.

**P12 (Cell):** the size of the pixelation cells, from tiny 2-pixel cells at 0% (almost the live picture) to big blocks at 100%. The grid is centred on the screen, so sweeping the slider zooms the pixelation in and out about the centre.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Crawl | 0–100% | Adds TV-style dot crawl along the edges; past 50% it spreads over the whole picture. 0% is clean. |
| K2 | Shape | -100–100% | Shape of the cells: flat and wide at -100%, square at 0, tall and narrow at +100%. |
| K3 | Gain | 0–100% | Strength of the outlines, from faint at 0% to bold, heavy edges at 100%. |
| K4 | Width | 1–8px | Thickness of the outlines, from 1 to 8 pixels. |
| K5 | Hold | 1–16x | How many cells share one colour, from 1 (each cell its own colour) to 16, giving broad blocks of colour behind the pixelation. |
| K6 | Smear | 0–100% | Colour drags behind the picture, up to 127 pixels; past 25% it also bleeds across into each new block. |
| S7 | Edges | Over / Only | Over: outlines drawn over the pixelated picture. Only: the outlines alone on plain paper. |
| S8 | Source | Cells / Raw | Cells: outlines trace the steps between neighbouring cells. Raw: outlines trace the edges of the live picture. |
| S9 | Chroma | Cells / Live | Cells: each block keeps one stored colour. Live: the colour flows down line by line inside the blocks. |
| S10 | Ink | Black / White | Draws the outlines in black or in white ink. |
| S11 | Tint | Colour / Mono | Colour: outlines take the cell colour. Mono: outlines are plain black or white. |
| P12 | Cell | 0–100% | Cell size from 2 pixels to big blocks; the pixelation zooms about the screen centre. |

## Presets

Default, Comic Cells, White Wire, Raw Crawl, Live Blocks, Thick Sketch.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 24 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
