# Vega

A grid of shapes swelling over a globe, after Vasarely's Vega; the cells pulse in travelling waves.

**P12 (Bulge):** how far the grid swells out. At 0 the grid is flat; at 100% a globe fills the screen height, with cells over three times larger at its centre and crowded at its rim.

## Controls

| | Control | Range | What it does |
|---|---|---|---|
| K1 | Scale | 0–100% | Cell size, from a fine grid of many cells to a few large ones. Zooms about the screen centre. |
| K2 | Shape | 0–100% | The shape inside each cell, changing smoothly from a square through a chamfered square and an octagon to a disc. |
| K3 | Depth | 0–100% | How much the travelling wave swells and shrinks the shapes. At 0 they stay one size. |
| K4 | Rate | -100–100 | Speed and direction of the wave. Still at the centre; faster towards either end, from one cycle a minute up to two cycles a second. |
| K5 | Colour | 1–16 | Chooses one of 16 colour palettes. |
| K6 | Camera | 0–100% | How strongly the picture swells the shapes: bright areas get bigger shapes, so the subject appears as a halftone under the lens. At 0 only the wave changes their size. |
| S7 | Wave | Smooth / Snap | Smooth swells and shrinks the shapes continuously. Snap makes them hold at big and small, then flip quickly. |
| S8 | Field | Linear / Radial | Linear runs the wave and colour scale diagonally. Radial sends them out in rings from the centre. |
| S9 | Lens | Bulge / Pinch | Bulge pushes the grid out as a globe. Pinch pulls it in as a funnel. |
| S10 | Grade | Off / On | Off draws every cell in one colour. On grades the cells through a scale of the palette's colours. |
| S11 | Source | Video / Osc | Video lets the input picture size the shapes; Osc uses a built-in drifting pattern of large diamonds instead. |
| P12 | Bulge | 0–100% | Lens strength, from a flat grid to a globe filling the screen. |

## Presets

Vega, Vega-Nor, Ink Globe, Funnel, Flip Dots, Halftone Lens.

## Technical notes

- Program type: processing; core `yuv444_30b`.
- Input-to-output latency: 36 clocks (`processing_delay_clks`).
- Built and timed at the full 74.25 MHz HD pixel clock.

## License

GPL-3.0-only. Copyright (C) 2026 czartroniks.
